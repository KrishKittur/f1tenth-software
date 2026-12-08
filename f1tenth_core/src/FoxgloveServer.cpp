#include <FoxgloveServer.hpp>
#include <MCAPLogger.hpp>
#include <ProtoRegistry.hpp>
#include <StateTracker.hpp>
#include <fstream>
#include <regex>
#include <spdlog/spdlog.h>

static constexpr uint16_t DEFAULT_FOXGLOVE_PORT = 5555;

static std::string to_lowercase(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c){ return static_cast<unsigned char>(std::tolower(c)); });
    return s;
}

static uint64_t nanoseconds_since_epoch() {
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::system_clock::now().time_since_epoch())
                        .count());
}

void core::FoxgloveServer::create(const std::string &parameters_file) {
    FoxgloveServer* expected = nullptr;
    FoxgloveServer* local = new FoxgloveServer(parameters_file);
    if(!_s_instance.compare_exchange_strong(expected, local, std::memory_order_release, std::memory_order_relaxed)) {
        // Already initialized, delete local instance
        delete local;
    }
}

core::FoxgloveServer& core::FoxgloveServer::instance() {
    FoxgloveServer* instance = _s_instance.load(std::memory_order_acquire);
    assert(instance != nullptr && "Foxglove server has not been initialized");
    return *instance;
}

void core::FoxgloveServer::destroy() {
    FoxgloveServer* instance = _s_instance.exchange(nullptr, std::memory_order_acq_rel);
    if (instance) {
        delete instance;
    }
}

core::FoxgloveServer::~FoxgloveServer() {
    {
        std::unique_lock lock(_send_mutex);
        _send_running = false;
    }
    _send_cv.notify_all();
    if (_send_thread.joinable()) _send_thread.join();

    _server->stop();
    spdlog::info("Destructed and stopped foxglove websocket server");
}

void core::FoxgloveServer::_init_params(const nlohmann::json &json_obj, const std::string &prefix) {
    for (auto &[key, value] : json_obj.items()) {
        std::string param_name = prefix.empty() ? to_lowercase(key) : prefix + "/" + to_lowercase(key);

        if (value.is_object()) {
            _init_params(value, param_name);
        } else {
            core::F1tenthParam param_value;
            if (value.is_boolean()) {
                param_value = value.get<bool>();
            } else if (value.is_number_float()) {
                param_value = value.get<float>();
            } else if (value.is_number_integer()) {
                param_value = value.get<int>();
            } else if (value.is_string()) {
                param_value = value.get<std::string>();
            } else {
                spdlog::error("Invalid parameter config type: {} for key: {}", value.type_name(), param_name);
                continue;
            }

            if (_foxglove_params_map.find(param_name) != _foxglove_params_map.end()) {
                spdlog::warn("Duplicate parameter detected: {}", param_name);
            } else {
                _foxglove_params_map[param_name] = param_value;
                spdlog::info("Added parameter: {}", param_name);
            }
        }
    }
}

core::FoxgloveServer::FoxgloveServer(const std::string &file_name) {

    // Read params data
    std::ifstream params_file(file_name);
    nlohmann::json init_param_data = nlohmann::json::parse(params_file);

    _init_params(init_param_data, "");

    // Instantiate handlers and create foxglove server
    const auto logHandler = [](foxglove::WebSocketLogLevel, char const *msg) {
        spdlog::info("{}", msg);
    };

    _server_options.capabilities.push_back("parameters");

    /* The teleop panel publishes geometry_msgs/Twist. It is a ROS type with no protobuf
       equivalent, so over a websocket connection the client encodes it as JSON */
    _server_options.capabilities.push_back(foxglove::CAPABILITY_CLIENT_PUBLISH);
    _server_options.supportedEncodings.push_back("json");
    _server_options.clientTopicWhitelistPatterns = {std::regex(".*")};
    _server = foxglove::ServerFactory::createServer<websocketpp::connection_hdl>("F1tenth_Foxglove", logHandler, _server_options);

    foxglove::ServerHandlers<foxglove::ConnHandle> hdlrs;

    hdlrs.subscribeHandler = [&](foxglove::ChannelId chanId, foxglove::ConnHandle clientHandle) {
        const auto clientStr = _server->remoteEndpointString(clientHandle);
        spdlog::info("Client {} subscribed to {}", clientStr, chanId);
    };

    hdlrs.unsubscribeHandler = [&](foxglove::ChannelId chanId, foxglove::ConnHandle clientHandle) {
        const auto clientStr = _server->remoteEndpointString(clientHandle);
        spdlog::info("Client {} unsubscribed from {}", clientStr, chanId);
    };

    hdlrs.clientAdvertiseHandler = [&](const foxglove::ClientAdvertisement &advertisement, foxglove::ConnHandle) {
        spdlog::info("Client advertised {} as {} ({})", advertisement.topic, advertisement.schemaName, advertisement.encoding);
    };

    hdlrs.clientUnadvertiseHandler = [&](foxglove::ClientChannelId channelId, foxglove::ConnHandle) {
        spdlog::info("Client unadvertised channel {}", channelId);
    };

    hdlrs.clientMessageHandler = [&](const foxglove::ClientMessage &msg, foxglove::ConnHandle) {
        if (msg.advertisement.encoding != "json") {
            spdlog::warn("Ignoring client message with unsupported encoding {}", msg.advertisement.encoding);
            return;
        }

        try {
            auto twist = nlohmann::json::parse(msg.getData(), msg.getData() + msg.getLength());
            core::TeleopCommand command;
            command.linear_x = twist.value("linear", nlohmann::json::object()).value("x", 0.0f);
            command.angular_z = twist.value("angular", nlohmann::json::object()).value("z", 0.0f);
            command.recv_time = std::chrono::steady_clock::now();
            StateTracker::instance().set_teleop_command(command);
        } catch (const nlohmann::json::exception &e) {
            spdlog::warn("Failed to parse teleop message: {}", e.what());
        }
    };

    hdlrs.parameterChangeHandler = [&](const std::vector<foxglove::Parameter> &params, const std::optional<std::string> &, foxglove::ConnHandle)
    {
        std::unordered_map<std::string, F1tenthParam> param_copy;
        {
            std::unique_lock lock(_parameter_mutex);
            for (const auto &incoming_param : params) {
                auto it = _foxglove_params_map.find(incoming_param.getName());
                if (it == _foxglove_params_map.end()) {
                    spdlog::warn("Couldn't find updated param {} in params map", incoming_param.getName());
                    continue;
                }
                std::optional<foxglove::Parameter> converted_param = _convert_foxglove_parameter(it->second, incoming_param);

                spdlog::info("trying to change param {}", incoming_param.getName());
                if (converted_param) {
                    it->second = _get_f1tenth_param(converted_param.value());
                }
            }
            param_copy = _foxglove_params_map;
        }
        MCAPLogger::instance().log_params(get_all_params()); /* Needed for showing param updates in the outputted MCAP file */
        _param_update_signal(param_copy);
    };

    hdlrs.parameterRequestHandler = [this](const std::vector<std::string> &, const std::optional<std::string> &request_id,
                                           foxglove::ConnHandle clientHandle) {
        std::vector<foxglove::Parameter> foxglove_params;
        {
            std::unique_lock lock(_parameter_mutex);
            for (auto &[key, value] : _foxglove_params_map) {
                if (auto param = _get_foxglove_parameter(key, value)) {
                    foxglove_params.push_back(param.value());
                }
            }
        }
        _server->publishParameterValues(clientHandle, foxglove_params, request_id);
    };

    std::vector<foxglove::ChannelWithoutId> channels;
    std::vector<std::string> topics;
    for (const auto *file_descriptor : registered_proto_files()) {
        for (int i = 0; i < file_descriptor->message_type_count(); ++i) {
            const google::protobuf::Descriptor *message_descriptor = file_descriptor->message_type(i);
            foxglove::ChannelWithoutId server_channel;
            server_channel.topic = std::string(message_descriptor->name());
            server_channel.encoding = "protobuf";
            server_channel.schemaName = std::string(message_descriptor->full_name());
            server_channel.schema = foxglove::base64Encode(serialize_fd_set(message_descriptor));
            topics.push_back(server_channel.topic);
            channels.push_back(std::move(server_channel));
        }
    }

    auto channel_ids = _server->addChannels(channels);
    for (size_t i = 0; i < channel_ids.size(); i++) {
        _name_to_id_map[topics[i]] = channel_ids[i];
    }

    _server->setHandlers(std::move(hdlrs));

    const auto port = static_cast<uint16_t>(get_param<int>("foxglove_port").value_or(DEFAULT_FOXGLOVE_PORT));
    _server->start("0.0.0.0", port);

    _send_running = true;
    _send_thread = std::thread([this]() { _broadcast_loop(); });
}

boost::signals2::connection core::FoxgloveServer::register_param_callback(std::function<void (const std::unordered_map<std::string, core::F1tenthParam> &)> callback) {
    return _param_update_signal.connect(callback);
}

nlohmann::json core::FoxgloveServer::get_all_params() {
    std::unique_lock lock(_parameter_mutex);
    nlohmann::json params_json;
    params_json["type"] = "object";

    for (const auto& [name, param_value] : _foxglove_params_map) {
        if (std::holds_alternative<bool>(param_value)) {
            params_json[name] = std::get<bool>(param_value);
        }
        else if (std::holds_alternative<float>(param_value)) {
            params_json[name] = std::get<float>(param_value);
        }
        else if (std::holds_alternative<int>(param_value)) {
            params_json[name] = std::get<int>(param_value);
        }
        else if (std::holds_alternative<std::string>(param_value)) {
            params_json[name] = std::get<std::string>(param_value);
        }
    }

    return params_json;
}

std::optional<foxglove::Parameter> core::FoxgloveServer::_convert_foxglove_parameter(core::F1tenthParam current_param, foxglove::Parameter incoming_param) {
    auto converted_current_param = _get_foxglove_parameter(incoming_param.getName(), current_param);
    if (!converted_current_param) {
        spdlog::warn("Failed to convert f1tenth param --> foxglove param while invoking _convert_foxglove_parameter");
        return std::nullopt;
    }
    if (converted_current_param.value().getType() == incoming_param.getType()) {
        return incoming_param;
    } else if (converted_current_param.value().getType() == foxglove::ParameterType::PARAMETER_INTEGER && incoming_param.getType() == foxglove::ParameterType::PARAMETER_DOUBLE) {
        return foxglove::Parameter(converted_current_param.value().getName(), static_cast<int64_t>(incoming_param.getValue().getValue<double>()));
    } else if (converted_current_param.value().getType() == foxglove::ParameterType::PARAMETER_DOUBLE && incoming_param.getType() == foxglove::ParameterType::PARAMETER_INTEGER) {
        return foxglove::Parameter(converted_current_param.value().getName(), static_cast<double>(incoming_param.getValue().getValue<int64_t>()));
    } else {
        spdlog::warn("Invalid parameter type conversion!");
        return std::nullopt;
    }
}

std::optional<foxglove::Parameter> core::FoxgloveServer::_get_foxglove_parameter(std::string set_name, core::F1tenthParam param) {
    if (std::holds_alternative<bool>(param)) {
        return foxglove::Parameter(set_name, std::get<bool>(param));
    } else if (std::holds_alternative<int>(param)) {
        return foxglove::Parameter(set_name, std::get<int>(param));
    } else if (std::holds_alternative<float>(param)) {
        return foxglove::Parameter(set_name, ((double)std::get<float>(param)));
    } else if (std::holds_alternative<double>(param)) {
        return foxglove::Parameter(set_name, std::get<double>(param));
    } else if (std::holds_alternative<std::string>(param)) {
        return foxglove::Parameter(set_name, std::get<std::string>(param));
    } else {
        spdlog::warn("{} unknown param variant type", set_name);
        return std::nullopt;
    }
}

core::F1tenthParam core::FoxgloveServer::_get_f1tenth_param(foxglove::Parameter param) {
    if (param.getValue().getType() == foxglove::ParameterType::PARAMETER_BOOL) {
        return param.getValue().getValue<bool>();
    } else if (param.getValue().getType() == foxglove::ParameterType::PARAMETER_INTEGER) {
        return ((int)param.getValue().getValue<int64_t>());
    } else if (param.getValue().getType() == foxglove::ParameterType::PARAMETER_DOUBLE) {
        return ((float)param.getValue().getValue<double>());
    } else if (param.getValue().getType() == foxglove::ParameterType::PARAMETER_STRING) {
        return param.getValue().getValue<std::string>();
    } else {
        spdlog::warn("unsupported param type");
        return std::monostate();
    }
}

void core::FoxgloveServer::send_live_telem_msg(std::shared_ptr<const google::protobuf::Message> msg, const std::string& topic) {
    const std::string name = topic.empty() ? std::string(msg->GetDescriptor()->name()) : topic;
    foxglove::ChannelId msg_chan_id;
    {
        std::unique_lock lock(_channel_mutex);
        auto channel = _name_to_id_map.find(name);
        if (channel == _name_to_id_map.end()) {
            // first message on this topic, advertise a channel for it
            foxglove::ChannelWithoutId server_channel;
            server_channel.topic = name;
            server_channel.encoding = "protobuf";
            server_channel.schemaName = std::string(msg->GetDescriptor()->full_name());
            server_channel.schema = foxglove::base64Encode(serialize_fd_set(msg->GetDescriptor()));
            channel = _name_to_id_map.emplace(name, _server->addChannels({server_channel})[0]).first;
        }
        msg_chan_id = channel->second;
    }

    OutgoingMsg out;
    out.channel_id = msg_chan_id;
    out.timestamp = nanoseconds_since_epoch();
    out.data = msg->SerializeAsString();
    {
        std::unique_lock lock(_send_mutex);
        if (_send_queue.size() >= MAX_SEND_QUEUE) {
            _send_queue.pop_front();
        }
        _send_queue.push_back(std::move(out));
    }
    _send_cv.notify_one();
}

void core::FoxgloveServer::_broadcast_loop() {
    std::deque<OutgoingMsg> batch;
    while (true) {
        {
            std::unique_lock lock(_send_mutex);
            _send_cv.wait(lock, [this]() { return !_send_queue.empty() || !_send_running; });
            if (!_send_running && _send_queue.empty()) {
                break;
            }
            batch.swap(_send_queue);
        }
        for (const auto &m : batch) {
            _server->broadcastMessage(m.channel_id, m.timestamp,
                                      reinterpret_cast<const uint8_t *>(m.data.data()), m.data.size());
        }
        batch.clear();
    }
}
