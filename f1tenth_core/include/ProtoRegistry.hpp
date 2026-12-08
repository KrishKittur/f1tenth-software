#pragma once

#include <queue>
#include <string>
#include <unordered_set>
#include <vector>

#include <google/protobuf/descriptor.h>
#include <google/protobuf/descriptor.pb.h>

#include <foxglove/CameraCalibration.pb.h>
#include <foxglove/CompressedImage.pb.h>
#include <foxglove/FrameTransform.pb.h>
#include <foxglove/LaserScan.pb.h>
#include <foxglove/PointCloud.pb.h>
#include <foxglove/PoseInFrame.pb.h>
#include <foxglove/PosesInFrame.pb.h>
#include <foxglove/RawImage.pb.h>
#include <foxglove/SceneUpdate.pb.h>

#include "f1tenth_msgs.pb.h"

namespace core {

    /**
     * Every proto file whose messages get a schema + channel up front in both the MCAP and Foxglove.
     * Referencing the descriptors directly (instead of looking files up by name) forces the
     * generated code to be linked into the static binary. Add new proto files here.
     */
    inline std::vector<const google::protobuf::FileDescriptor *> registered_proto_files() {
        return {
            f1tenth_msgs::McapInfo::descriptor()->file(),
            foxglove::LaserScan::descriptor()->file(),
            foxglove::PointCloud::descriptor()->file(),
            foxglove::PoseInFrame::descriptor()->file(),
            foxglove::PosesInFrame::descriptor()->file(),
            foxglove::FrameTransform::descriptor()->file(),
            foxglove::SceneUpdate::descriptor()->file(),
            foxglove::CameraCalibration::descriptor()->file(),
            foxglove::CompressedImage::descriptor()->file(),
            foxglove::RawImage::descriptor()->file(),
        };
    }

    /**
     * Serializes a message's file descriptor and all of its dependencies into a FileDescriptorSet,
     * which is the schema format both MCAP and Foxglove expect for protobuf.
     */
    inline std::string serialize_fd_set(const google::protobuf::Descriptor *toplevel_descriptor) {
        google::protobuf::FileDescriptorSet fd_set;
        std::queue<const google::protobuf::FileDescriptor *> to_add;
        to_add.push(toplevel_descriptor->file());
        std::unordered_set<std::string> seen_dependencies;
        while (!to_add.empty()) {
            const google::protobuf::FileDescriptor *next = to_add.front();
            to_add.pop();
            next->CopyTo(fd_set.add_file());
            for (int i = 0; i < next->dependency_count(); ++i) {
                const auto &dep = next->dependency(i);
                if (seen_dependencies.insert(std::string(dep->name())).second) {
                    to_add.push(dep);
                }
            }
        }
        return fd_set.SerializeAsString();
    }
}
