#define MCAP_IMPLEMENTATION
#include <filesystem>
#include <fstream>

#include <MCAPLogger.hpp>
#include <mcap/reader.hpp>   // reader implementation lives here with the writer's (used by ReplayComms)
#include <ProtoRegistry.hpp>

static constexpr const char* CONFIG_TOPIC = "f1tenth_configuration";

/****************************************************************
 * HELPER METHODS
 ****************************************************************/

/* Log files are numbered 1.mcap, 2.mcap, ... so the next one is one past the largest */
static std::string get_logfile_name(const std::filesystem::path& dir_path) {
    int max_file_number = 0;

    for (const auto& entry : std::filesystem::directory_iterator(dir_path)) {
        if (!entry.is_regular_file()) continue;
        std::string filename = entry.path().filename().string();
        try {
            max_file_number = std::max(max_file_number, std::stoi(filename));
        } catch (const std::exception&) {
            spdlog::debug("Skipping non-numeric file: {}", filename);
        }
    }

    return std::to_string(max_file_number + 1) + ".mcap";
}

static nlohmann::json generate_json_schema(const nlohmann::json& obj) {
    nlohmann::json schema;

    if (obj.is_object()) {
        schema["type"] = "object";
        schema["properties"] = nlohmann::json::object();
        for (auto& [key, value] : obj.items()) {
            schema["properties"][key] = generate_json_schema(value);
        }
    } else if (obj.is_array()) {
        schema["type"] = "array";
        if (!obj.empty()) {
            schema["items"] = generate_json_schema(obj[0]);
        }
    } else if (obj.is_boolean()) {
        schema["type"] = "boolean";
    } else if (obj.is_number_integer()) {
        schema["type"] = "integer";
    } else if (obj.is_number_float()) {
        schema["type"] = "number";
    } else if (obj.is_string()) {
        schema["type"] = "string";
    } else if (obj.is_null()) {
        schema["type"] = "null";
    }

    return schema;
}

/****************************************************************
 * PUBLIC CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
void core::MCAPLogger::create(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file) {
    MCAPLogger* expected = nullptr;
    MCAPLogger* local = new MCAPLogger(base_dir, options, params_file);
    if(!_s_instance.compare_exchange_strong(expected, local, std::memory_order_release, std::memory_order_relaxed)) {
        // Already initialized, delete local instance
        delete local;
    }
}

core::MCAPLogger& core::MCAPLogger::instance() {
    MCAPLogger* instance = _s_instance.load(std::memory_order_acquire);
    assert(instance != nullptr && "MCAPLogger has not been initialized");
    return *instance;
}

void core::MCAPLogger::destroy() {
    MCAPLogger* instance = _s_instance.exchange(nullptr, std::memory_order_acq_rel);
    if (instance) {
        delete instance;
    }
}

core::MCAPLogger::~MCAPLogger() {
    spdlog::info("Destructing mcap logger");
    stop_logging();
    close_active_mcap();
}

std::tuple<std::string, bool> core::MCAPLogger::status() {
    std::lock_guard lock(_input_buffer_mutex);
    return std::make_tuple(_log_name, _logging);
}

int core::MCAPLogger::open_new_mcap() {
    std::filesystem::path dir(_base_dir);
    std::error_code ec;
    std::filesystem::create_directories(dir, ec);
    if (ec) {
        spdlog::error("Failed to create recordings dir {}: {}", dir.string(), ec.message());
        return -1;
    }

    const std::string log_name = (dir / get_logfile_name(dir)).string();
    spdlog::info("Attempting to open new MCAP file: {}", log_name);

    const auto res = _writer.open(log_name, _options);
    if (!res.ok()) {
        spdlog::error("Failed to open {} for writing: {}", log_name, res.message);
        return -1;
    }

    _name_to_id_map.clear();
    _type_to_schema_id_map.clear();

    for (const auto *file_descriptor : registered_proto_files()) {
        for (int i = 0; i < file_descriptor->message_type_count(); i++) {
            const google::protobuf::Descriptor *message_descriptor = file_descriptor->message_type(i);
            const std::string name(message_descriptor->name());
            mcap::Schema schema(std::string(message_descriptor->full_name()), "protobuf", serialize_fd_set(message_descriptor));
            _writer.addSchema(schema);
            mcap::Channel channel(name, "protobuf", schema.id);
            _writer.addChannel(channel);
            _name_to_id_map[name] = channel.id;
            _type_to_schema_id_map[name] = schema.id;
        }
    }

    spdlog::info("Successfully added message descriptions to mcap");

    mcap::Schema config_schema(CONFIG_TOPIC, "jsonschema", _params_schema_json.dump());
    _writer.addSchema(config_schema);
    mcap::Channel config_channel(CONFIG_TOPIC, "json", config_schema.id);
    _writer.addChannel(config_channel);
    _name_to_id_map[CONFIG_TOPIC] = config_channel.id;

    {
        std::lock_guard lock(_input_buffer_mutex);
        _log_name = log_name;
        _file_open = true;
    }

    log_params(_initial_params);

    spdlog::info("Successfully added params schema");

    return 0;
}

int core::MCAPLogger::close_active_mcap() {
    std::lock_guard lock(_input_buffer_mutex);
    if (!_file_open) return 0;
    spdlog::info("Closing mcap {}", _log_name);
    _writer.close();
    _file_open = false;
    _log_name = "NONE";

    return 0;
}

void core::MCAPLogger::init_logging() {
    {
        std::lock_guard lock(_input_buffer_mutex);
        if (_logging) return;
        _logging = true;
    }
    _msg_log_thread = std::thread([this]() { _handle_log_to_file(); });
    spdlog::info("Msg log thread spawned");
}

void core::MCAPLogger::stop_logging() {
    {
        std::unique_lock lock(_input_buffer_mutex);
        _logging = false;
    }

    _input_buffer_cv.notify_all();
    if (_msg_log_thread.joinable()) {
        _msg_log_thread.join();
    }
}

int core::MCAPLogger::log_msg(core::MsgType message, const std::string &topic) {
    mcap::Timestamp log_time = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    RawMessage_s new_message;
    new_message.log_time = log_time;
    new_message.serialized_data = message->SerializeAsString();
    new_message.type_name = std::string(message->GetDescriptor()->name());
    new_message.message_name = topic.empty() ? new_message.type_name : topic;
    {
        std::unique_lock lock(_input_buffer_mutex);
        if (!_logging || !_file_open) return -1;
        _input_buffer.push_back(std::move(new_message));
    }
    _input_buffer_cv.notify_one();

    return 0;
}

int core::MCAPLogger::log_params(nlohmann::json params) {
    mcap::Timestamp log_time = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

    RawMessage_s msg;
    msg.log_time = log_time;
    msg.serialized_data = params.dump();
    msg.message_name = CONFIG_TOPIC;
    {
        std::unique_lock lock(_input_buffer_mutex);
        if (!_file_open) return -1;
        _input_buffer.push_back(std::move(msg));
    }
    _input_buffer_cv.notify_one();

    return 0;
}

/****************************************************************
 * PRIVATE CLASS METHOD IMPLEMENTATIONS
 ****************************************************************/
core::MCAPLogger::MCAPLogger(const std::string &base_dir, const mcap::McapWriterOptions &options, const std::string &params_file)
    : _options(options), _base_dir(base_dir) {
    std::ifstream raw_param_file(params_file);
    nlohmann::json params_config = nlohmann::json::parse(raw_param_file);
    _initial_params = params_config; // Used in open_new_mcap to log initial params
    _params_schema_json = generate_json_schema(params_config);
}

void core::MCAPLogger::_handle_log_to_file() {
    std::deque<RawMessage_s> write_buffer;

    while (true) {
        {
            std::unique_lock lock(_input_buffer_mutex);
            _input_buffer_cv.wait(lock, [this](){ return !_input_buffer.empty() || !_logging; });
            if (!_logging && _input_buffer.empty()) {
                break;
            }

            write_buffer.swap(_input_buffer);
        }

        for (auto &msg : write_buffer) {
            mcap::Message msg_to_log;
            msg_to_log.data = reinterpret_cast<const std::byte *>(msg.serialized_data.data());
            msg_to_log.dataSize = msg.serialized_data.size();

            msg_to_log.logTime = msg.log_time;
            msg_to_log.publishTime = msg.log_time;

            auto channel = _name_to_id_map.find(msg.message_name);
            if (channel == _name_to_id_map.end()) {
                auto schema = _type_to_schema_id_map.find(msg.type_name);
                if (schema == _type_to_schema_id_map.end()) {
                    spdlog::warn("No schema for type {} (topic {}). Add its proto file to ProtoRegistry.hpp", msg.type_name, msg.message_name);
                    continue;
                }
                // first message on this topic, add a channel for it with its message type's schema
                mcap::Channel new_channel(msg.message_name, "protobuf", schema->second);
                _writer.addChannel(new_channel);
                channel = _name_to_id_map.emplace(msg.message_name, new_channel.id).first;
            }
            msg_to_log.channelId = channel->second;
            auto write_res = _writer.write(msg_to_log);
            if (!write_res.ok()) {
                spdlog::error("Failed to write mcap message on {}: {}", msg.message_name, write_res.message);
            }
        }
        write_buffer.clear();
    }
}
