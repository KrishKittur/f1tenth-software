from conan import ConanFile


class F1tenthSoftware(ConanFile):
    name = "f1tenth"
    version = "1.0.0-dev"
    settings = ["os", "compiler", "build_type", "arch"]
    generators = "CMakeDeps", "CMakeToolchain"

    def requirements(self):
        self.requires("fmt/10.2.1", override=True)
        self.requires("boost/1.84.0")  # signals2 for param callbacks
        self.requires("foxglove-websocket/1.4.0", transitive_headers=True)
        self.requires("foxglove-schemas-protobuf/0.25.1", transitive_headers=True)
        self.requires("protobuf/5.29.3", transitive_headers=True)
        self.requires("spdlog/1.13.0")
        self.requires("mcap/2.0.2")
        self.requires("zstd/1.5.5")
        self.requires("eigen/3.4.0", transitive_headers=True)
        self.requires("libjpeg-turbo/3.1.0")
        # ORB-SLAM3 (f1tenth_slam): only the modules it uses
        self.requires("opencv/4.14.0", options={
            "shared": False,
            "imgproc": True,
            "features2d": True,
            "flann": True,
            "calib3d": True,
            **dict.fromkeys((
                "imgcodecs", "dnn", "gapi", "highgui", "ml", "objdetect", "photo", "stitching",
                "video", "videoio", "with_eigen", "with_cuda", "with_opencl", "with_jpeg", "with_png",
                "with_tiff", "with_jpeg2000", "with_openexr", "with_webp",
            ), False),
        })

    def build_requirements(self):
        # protoc that runs on the build machine, used to generate f1tenth_msgs
        self.tool_requires("protobuf/5.29.3")
