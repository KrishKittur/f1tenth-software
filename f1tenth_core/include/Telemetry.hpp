#pragma once

#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <foxglove/FrameTransform.pb.h>

#include <MCAPLogger.hpp>
#include <FoxgloveServer.hpp>

namespace core {

/**
 * Global method for simultaneously logging to an MCAP and streaming to the Foxglove client.
 *
 * @param msg The protobuf message to log and stream.
 * @param topic Topic to publish on, defaults to the message type name.
*/
inline void log(std::shared_ptr<const google::protobuf::Message> msg, const std::string& topic = {}) {
    if (!msg) {
        return;
    }
    const std::string t = topic.empty() ? std::string(msg->GetDescriptor()->name()) : topic;
    MCAPLogger::instance().log_msg(msg, t);
    FoxgloveServer::instance().send_live_telem_msg(msg, t);
}

/**
 * Logs the given protobuf message to the MCAP file only.
 */
inline void log_mcap_only(std::shared_ptr<const google::protobuf::Message> msg, const std::string &topic = "") {
    MCAPLogger::instance().log_msg(msg, topic);
}

/**
 * Logs the given protobuf message to the Foxglove client only.
 */
inline void log_foxglove_only(std::shared_ptr<const google::protobuf::Message> msg, const std::string &topic = "") {
    FoxgloveServer::instance().send_live_telem_msg(msg, topic);
}

/**
 * Publishes a parent <- child transform on the tf topic
 *
 * @param parent_frame_id the parent frame
 * @param child_frame_id the child frame
 * @param timestamp_ns host time the transform is valid at
 * @param T_parent_child pose of the child frame expressed in the parent frame
 */
inline void publish_transform(const std::string& parent_frame_id, const std::string& child_frame_id,
                              uint64_t timestamp_ns, const Eigen::Isometry3d& T_parent_child) {
    auto tf = std::make_shared<foxglove::FrameTransform>();
    tf->mutable_timestamp()->set_seconds(static_cast<int64_t>(timestamp_ns / 1000000000ULL));
    tf->mutable_timestamp()->set_nanos(static_cast<int32_t>(timestamp_ns % 1000000000ULL));
    tf->set_parent_frame_id(parent_frame_id);
    tf->set_child_frame_id(child_frame_id);

    const Eigen::Vector3d t = T_parent_child.translation();
    tf->mutable_translation()->set_x(t.x());
    tf->mutable_translation()->set_y(t.y());
    tf->mutable_translation()->set_z(t.z());

    const Eigen::Quaterniond q(T_parent_child.linear());
    tf->mutable_rotation()->set_x(q.x());
    tf->mutable_rotation()->set_y(q.y());
    tf->mutable_rotation()->set_z(q.z());
    tf->mutable_rotation()->set_w(q.w());

    log(tf, "tf");
}

}
