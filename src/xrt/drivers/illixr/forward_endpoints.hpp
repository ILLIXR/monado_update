#pragma once

#include "illixr/data_format/openxr_payloads.h"
#include "illixr/network/tcp_forward.hpp"
#include "illixr/phonebook.hpp"
#include "topic_registry.hpp"

#include <algorithm>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <spdlog/spdlog.h>
#include <string>
#include <vector>

namespace ILLIXR {

/*
 * XR_IXR_switchboard endpoints for the TCP forwarder (see forward.h). Like the netcode endpoints,
 * they subclass topic_endpoint directly: CONTROL calls the tcp_forward service, and STATUS packs its
 * forwards into the app's buffer. Register them with register_forward_endpoints() below.
 */

// The result for a command the forwarder could not carry out. Replace it with a dedicated code if
// you add one; until then the app sees a failed publish, which is all it checks.
constexpr xrt_result_t XRT_FORWARD_COMMAND_FAILED = XRT_ERROR_ILLIXR_PAYLOAD_MISMATCH;

inline bool forward_payload_matches(const xrt_illixr_payload_info& info, uint32_t data_type) {
	return info.data_type == data_type && info.data_version == IXR_FORWARD_DATA_VERSION;
}

/**
 * What the two endpoints share: the tcp_forward service, looked up on first use so plugin load order
 * does not matter, and the app's request id for each forward it opened.
 */
class forward_endpoint_state {
public:
	explicit forward_endpoint_state(const phonebook* pb)
	    : phonebook_{pb} { }

	/** The service, or null if the tcp_forward plugin is not loaded. */
	std::shared_ptr<network::tcp_forward> service() {
		std::lock_guard<std::mutex> lock{mutex_};
		if (!service_ && phonebook_->has_impl<network::tcp_forward>()) {
			service_ = phonebook_->lookup_impl<network::tcp_forward>();
		}
		return service_;
	}

	void remember(uint32_t forward_id, uint32_t request_id) {
		std::lock_guard<std::mutex> lock{mutex_};
		request_ids_[forward_id] = request_id;
	}

	void forget(uint32_t forward_id) {
		std::lock_guard<std::mutex> lock{mutex_};
		request_ids_.erase(forward_id);
	}

	/** Drop the request ids of forwards that no longer exist, e.g. closed through the service directly. */
	void retain(const std::vector<uint32_t>& open_ids) {
		std::lock_guard<std::mutex> lock{mutex_};
		for (auto it = request_ids_.begin(); it != request_ids_.end();) {
			if (std::find(open_ids.begin(), open_ids.end(), it->first) == open_ids.end()) {
				it = request_ids_.erase(it);
			} else {
				++it;
			}
		}
	}

	[[nodiscard]] uint32_t request_id(uint32_t forward_id) const {
		std::lock_guard<std::mutex> lock{mutex_};
		auto                        it = request_ids_.find(forward_id);
		return it != request_ids_.end() ? it->second : 0;
	}

private:
	const phonebook*                      phonebook_;
	mutable std::mutex                    mutex_;
	std::shared_ptr<network::tcp_forward> service_;
	std::map<uint32_t, uint32_t>          request_ids_; // forward id -> the app's request id
};

// App -> ILLIXR: open or close a forward.
class forward_control_endpoint : public topic_endpoint {
public:
	explicit forward_control_endpoint(std::shared_ptr<forward_endpoint_state> state)
	    : state_{std::move(state)} { }

	xrt_result_t publish(const xrt_illixr_payload_info& info, const void* data) override {
		if (!forward_payload_matches(info, IXR_DATA_TYPE_FORWARD_CONTROL) || info.data_size != sizeof(forward_control) ||
		    data == nullptr) {
			return XRT_ERROR_ILLIXR_PAYLOAD_MISMATCH;
		}
		forward_control control;
		std::memcpy(&control, data, sizeof(control));
		control.host[IXR_FORWARD_HOST_LENGTH - 1] = '\0';

		std::shared_ptr<network::tcp_forward> service = state_->service();
		if (!service) {
			spdlog::get("illixr")->error("[forward_endpoints] The tcp_forward plugin is not loaded");
			return XRT_ERROR_ILLIXR_TOPIC_UNAVAILABLE;
		}

		switch (control.command) {
		case IXR_FORWARD_COMMAND_OPEN: {
			if (control.port == 0 || control.port > 65535 || control.host[0] == '\0') {
				return XRT_ERROR_ILLIXR_PAYLOAD_MISMATCH;
			}
			try {
				network::forward_status status = service->open(control.host, static_cast<uint16_t>(control.port));
				state_->remember(status.id, control.request_id);
				return XRT_SUCCESS;
			} catch (const std::exception& error) {
				spdlog::get("illixr")->error("[forward_endpoints] Cannot forward to {}:{}: {}", control.host, control.port,
				                             error.what());
				return XRT_FORWARD_COMMAND_FAILED;
			}
		}
		case IXR_FORWARD_COMMAND_CLOSE:
			if (!service->close(control.forward_id)) {
				return XRT_FORWARD_COMMAND_FAILED;
			}
			state_->forget(control.forward_id);
			return XRT_SUCCESS;
		default:
			return XRT_ERROR_ILLIXR_PAYLOAD_MISMATCH;
		}
	}

private:
	std::shared_ptr<forward_endpoint_state> state_;
};

// ILLIXR -> app: every open forward.
class forward_status_endpoint : public topic_endpoint {
public:
	explicit forward_status_endpoint(std::shared_ptr<forward_endpoint_state> state)
	    : state_{std::move(state)} { }

	xrt_result_t read_latest(xrt_illixr_payload_info& info, void* data) override {
		if (!forward_payload_matches(info, IXR_DATA_TYPE_FORWARD_STATUS)) {
			return XRT_ERROR_ILLIXR_PAYLOAD_MISMATCH;
		}
		info.data_size    = 0;
		info.sequence     = 0;
		info.timestamp_ns = 0;

		std::shared_ptr<network::tcp_forward> service = state_->service();
		if (!service) {
			// Nothing can have been opened.
			return XRT_SUCCESS;
		}

		std::vector<forward_entry> entries;
		std::vector<uint32_t>      open_ids;
		for (const network::forward_status& status : service->status()) {
			open_ids.push_back(status.id);
			forward_entry entry{};
			entry.forward_id         = status.id;
			entry.request_id         = state_->request_id(status.id);
			entry.local_port         = status.local_port;
			entry.target_port        = status.target_port;
			entry.active_connections = status.active_connections;
			entry.total_connections  = status.total_connections;
			entry.bytes_to_target    = status.bytes_to_target;
			entry.bytes_from_target  = status.bytes_from_target;
			entries.push_back(entry);
		}
		state_->retain(open_ids);

		// As with every reader: always report the size. Copy only if everything fits, so the app never
		// sees part of the list.
		const std::size_t needed = entries.size() * sizeof(forward_entry);
		info.data_size           = static_cast<uint32_t>(needed);
		if (needed > 0 && data != nullptr && needed <= info.data_capacity) {
			std::memcpy(data, entries.data(), needed);
		}
		return XRT_SUCCESS;
	}

private:
	std::shared_ptr<forward_endpoint_state> state_;
};

/**
 * Register the two forwarder topics, alongside the add_writer/add_reader calls. The tcp_forward plugin
 * must also be loaded into Monado's ILLIXR runtime; until it is, OPEN fails and STATUS is empty.
 */
inline void register_forward_endpoints(topic_registry& registry, const phonebook* pb) {
	auto state = std::make_shared<forward_endpoint_state>(pb);
	registry.add_endpoint(IXR_TOPIC_FORWARD_CONTROL, std::make_unique<forward_control_endpoint>(state));
	registry.add_endpoint(IXR_TOPIC_FORWARD_STATUS, std::make_unique<forward_status_endpoint>(state));
}

} // namespace ILLIXR
