// Reuse the installed RTAB-Map component; only scheduling and RNG policy live
// here.
#include <ament_index_cpp/get_package_prefix.hpp>
#include <atomic>
#include <class_loader/class_loader.hpp>
#include <cstdlib>
#include <iostream>
#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/node_factory.hpp>
#include <stdexcept>

/// @brief Deterministic single-threaded launcher for RTAB-Map's CoreWrapper.
/// @details Fixes RNG seeds and OpenCV thread count, loads CoreWrapper via
/// rclcpp_components, and aborts cleanly if /clock regresses so stale TF/map
/// state can never leak across epochs.
int main(int argc, char** argv) {
    try {
        constexpr int seed = 5910;
        std::srand(seed);
        cv::setNumThreads(1);
        cv::setRNGSeed(seed);
        rclcpp::init(argc, argv);
        // Instantiate through the public factory, so optional build features in
        // CoreWrapper's private layout remain owned by its installed library.
        const auto library =
            ament_index_cpp::get_package_prefix("rtabmap_slam") +
            "/lib/librtabmap_slam_plugins.so";
        class_loader::ClassLoader loader(library);
        auto factory = loader.createInstance<rclcpp_components::NodeFactory>(
            "rclcpp_components::NodeFactoryTemplate<rtabmap_slam::"
            "CoreWrapper>");
        auto instance = factory->create_node_instance(rclcpp::NodeOptions{});
        std::cout
            << "IndoorSensing backend policy: CoreWrapper component, seed="
            << seed << ", OpenCV threads=" << cv::getNumThreads()
            << ", SingleThreadedExecutor" << std::endl;
        rclcpp::executors::SingleThreadedExecutor executor;
        // CoreWrapper's TF thread retains its last correction independently of
        // the exporter. A new clock epoch must retire the entire component,
        // rather than only invalidate the exported map status.
        std::atomic<bool> clock_regressed{false};
        auto lifecycle = std::make_shared<rclcpp::Node>(
            "offline_backend_lifecycle",
            rclcpp::NodeOptions{}
                .use_global_arguments(false)
                .parameter_overrides(
                    {rclcpp::Parameter("use_sim_time", true)}));
        rcl_jump_threshold_t threshold{};
        threshold.min_backward.nanoseconds = -1;
        auto clock_jump = lifecycle->get_clock()->create_jump_callback(
            nullptr,
            [&executor, &clock_regressed](const rcl_time_jump_t& jump) {
                if (jump.delta.nanoseconds < 0) {
                    clock_regressed.store(true);
                    executor.cancel();
                }
            },
            threshold);
        executor.add_node(lifecycle);
        executor.add_node(instance.get_node_base_interface());
        executor.spin();
        executor.remove_node(instance.get_node_base_interface());
        executor.remove_node(lifecycle);
        if (rclcpp::ok())
            rclcpp::shutdown();
        // instance is destroyed before factory/loader; CoreWrapper saves its
        // DB.
        if (clock_regressed.load()) {
            std::cerr << "backend stopped: clock epoch regressed; new run, "
                         "database and map_id required"
                      << std::endl;
            return 1;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "backend startup/runtime failure: " << error.what()
                  << std::endl;
        if (rclcpp::ok())
            rclcpp::shutdown();
        return 1;
    }
}
