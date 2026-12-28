#include "steelhead_mission/mission_runner.hpp"

#include <filesystem>
#include <sstream>
#include <vector>

#include "ament_index_cpp/get_package_share_path.hpp"

#include "steelhead_mission/register_nodes.hpp"

using std::placeholders::_1;


namespace mission
{


    MissionRunner::MissionRunner(const rclcpp::NodeOptions & options)
    : Node("mission_runner", options),
      tree_active_(false),
      active_mode_(steelhead_interfaces::msg::ControlMode::ASSISTED),
      has_active_mode_(false)
    {
        this->declare_parameter<std::string>("mission_file", "gate_only.xml");
        this->declare_parameter<double>("tick_rate_hz", 20.0);
        this->declare_parameter<int>("groot_port", 1667);
        this->declare_parameter<bool>("reactive_mode", false);
        this->declare_parameter<double>("mode_ack_timeout_sec", 1.5);

        mission_file_ = this->get_parameter("mission_file").as_string();
        tick_rate_hz_ = this->get_parameter("tick_rate_hz").as_double();
        groot_port_ = static_cast<int>(this->get_parameter("groot_port").as_int());
        reactive_mode_ = this->get_parameter("reactive_mode").as_bool();
        mode_ack_timeout_sec_ = this->get_parameter("mode_ack_timeout_sec").as_double();

        state_pub_ = this->create_publisher<std_msgs::msg::String>("mission/state", 10);
        hover_adjust_pub_ = this->create_publisher<steelhead_interfaces::msg::HoverAdjustment>(
            "controls/hover_adjust", 10
        );

        if (reactive_mode_)
        {
            mode_pub_ = this->create_publisher<steelhead_interfaces::msg::ControlMode>(
                "controls/mode", 10
            );

            task_sub_ = this->create_subscription<std_msgs::msg::String>(
                "mission/task", 10,
                std::bind(&MissionRunner::taskCallback, this, _1)
            );

            rclcpp::QoS mode_qos(1);
            mode_qos.reliable();
            mode_qos.transient_local();
            active_mode_sub_ = this->create_subscription<steelhead_interfaces::msg::ControlMode>(
                "controls/active_mode", mode_qos,
                std::bind(&MissionRunner::activeModeCallback, this, _1)
            );
        }
    }


    int MissionRunner::run()
    {
        registerTaskNodes(factory_, this->shared_from_this());

        const std::string xml_path = resolveMissionPath(mission_file_);
        if (reactive_mode_)
        {
            return runReactive(xml_path);
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Loading behavior tree from '%s' (tick_rate=%.1f Hz, groot_port=%d)",
            xml_path.c_str(), tick_rate_hz_, groot_port_
        );

        try
        {
            tree_ = factory_.createTreeFromFile(xml_path);
        }
        catch (const std::exception & ex)
        {
            RCLCPP_FATAL(
                this->get_logger(),
                "Failed to load behavior tree '%s': %s",
                xml_path.c_str(), ex.what()
            );
            return 1;
        }

        cout_logger_ = std::make_unique<BT::StdCoutLogger>(tree_);
        if (groot_port_ > 0)
        {
            try
            {
                groot_publisher_ = std::make_unique<BT::Groot2Publisher>(
                    tree_, static_cast<unsigned>(groot_port_)
                );
                RCLCPP_INFO(
                    this->get_logger(),
                    "Groot2 publisher listening on TCP port %d",
                    groot_port_
                );
            }
            catch (const std::exception & ex)
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Could not start Groot2Publisher on port %d: %s",
                    groot_port_, ex.what()
                );
            }
        }

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(this->shared_from_this());

        rclcpp::WallRate rate(tick_rate_hz_ > 0.0 ? tick_rate_hz_ : 20.0);
        BT::NodeStatus status = BT::NodeStatus::RUNNING;
        std::string last_status_text;

        while (rclcpp::ok() && status == BT::NodeStatus::RUNNING)
        {
            executor.spin_some();
            status = tree_.tickExactlyOnce();

            std::string status_text = formatActiveStatus(status);
            if (status_text != last_status_text)
            {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Mission status: %s",
                    status_text.c_str()
                );
                last_status_text = status_text;
            }
            publishStatus(status_text);

            rate.sleep();
        }

        if (status == BT::NodeStatus::RUNNING)
        {
            tree_.haltTree();
        }
        publishZeroWrench();

        const std::string final_text = formatActiveStatus(status);
        publishStatus(final_text);
        RCLCPP_INFO(
            this->get_logger(),
            "Mission finished with status: %s",
            BT::toStr(status).c_str()
        );

        return status == BT::NodeStatus::SUCCESS ? 0 : 1;
    }


    std::string MissionRunner::resolveMissionPath(const std::string & mission_file) const
    {
        std::filesystem::path candidate(mission_file);
        if (candidate.is_absolute() || std::filesystem::exists(candidate))
        {
            return candidate.string();
        }

        std::filesystem::path share_dir =
            ament_index_cpp::get_package_share_path("steelhead_mission");
        return (share_dir / "missions" / candidate).string();
    }


    int MissionRunner::runReactive(const std::string & xml_path)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Loading reactive behavior trees from '%s' (tick_rate=%.1f Hz, groot_port=%d)",
            xml_path.c_str(), tick_rate_hz_, groot_port_
        );

        try
        {
            factory_.registerBehaviorTreeFromFile(xml_path);
        }
        catch (const std::exception & ex)
        {
            RCLCPP_FATAL(
                this->get_logger(),
                "Failed to register behavior trees from '%s': %s",
                xml_path.c_str(), ex.what()
            );
            return 1;
        }

        const auto ids = factory_.registeredBehaviorTrees();
        registered_tree_ids_.insert(ids.begin(), ids.end());

        std::ostringstream id_list;
        size_t idx = 0;
        for (const auto & id : registered_tree_ids_)
        {
            if (idx++ > 0)
            {
                id_list << ", ";
            }
            id_list << id;
        }
        RCLCPP_INFO(
            this->get_logger(),
            "Reactive mission_runner ready with tasks: [%s]",
            id_list.str().c_str()
        );

        rclcpp::executors::SingleThreadedExecutor executor;
        executor.add_node(this->shared_from_this());

        rclcpp::WallRate rate(tick_rate_hz_ > 0.0 ? tick_rate_hz_ : 20.0);
        publishStatus("IDLE");
        last_status_text_ = "IDLE";

        while (rclcpp::ok())
        {
            executor.spin_some();

            if (!pending_task_.empty())
            {
                if (has_active_mode_ &&
                    active_mode_ == steelhead_interfaces::msg::ControlMode::AUTO)
                {
                    const std::string next_task = pending_task_;
                    pending_task_.clear();
                    if (!startTaskTree(next_task))
                    {
                        publishMode(steelhead_interfaces::msg::ControlMode::ASSISTED);
                        publishStatus("IDLE [START FAILED: " + next_task + "]");
                    }
                }
                else
                {
                    const double elapsed = std::chrono::duration<double>(
                        std::chrono::steady_clock::now() - mode_request_time_).count();
                    if (elapsed >= mode_ack_timeout_sec_)
                    {
                        RCLCPP_WARN(
                            this->get_logger(),
                            "Timed out waiting for AUTO mode ack for task '%s' (active_mode=%u).",
                            pending_task_.c_str(),
                            static_cast<unsigned>(active_mode_)
                        );
                        const std::string timed_out_task = pending_task_;
                        pending_task_.clear();
                        publishStatus("IDLE [MODE TIMEOUT: " + timed_out_task + "]");
                    }
                }
            }

            if (tree_active_)
            {
                BT::NodeStatus status = tree_.tickExactlyOnce();
                if (status == BT::NodeStatus::RUNNING)
                {
                    std::string status_text = formatActiveStatus(status);
                    if (status_text != last_status_text_)
                    {
                        RCLCPP_INFO(
                            this->get_logger(),
                            "Task '%s': %s",
                            active_task_.c_str(),
                            status_text.c_str()
                        );
                        last_status_text_ = status_text;
                    }
                    publishStatus(status_text);
                }
                else
                {
                    const std::string finished_task = active_task_;
                    const std::string final_text = formatActiveStatus(status);
                    stopActiveTree(false);
                    publishMode(steelhead_interfaces::msg::ControlMode::ASSISTED);
                    last_status_text_ = final_text;
                    publishStatus(final_text);
                    RCLCPP_INFO(
                        this->get_logger(),
                        "Task '%s' finished with status: %s (returning to ASSISTED).",
                        finished_task.c_str(),
                        BT::toStr(status).c_str()
                    );
                }
            }
            else if (!last_status_text_.empty())
            {
                publishStatus(last_status_text_);
            }

            rate.sleep();
        }

        if (tree_active_)
        {
            stopActiveTree(true);
        }

        return 0;
    }


    void MissionRunner::taskCallback(const std_msgs::msg::String::SharedPtr msg)
    {
        const std::string task_id = msg->data;
        if (task_id.empty() || task_id == "abort")
        {
            RCLCPP_INFO(this->get_logger(), "Received task abort request.");
            pending_task_.clear();
            if (tree_active_)
            {
                stopActiveTree(true);
            }
            publishMode(steelhead_interfaces::msg::ControlMode::ASSISTED);
            return;
        }

        if (registered_tree_ids_.find(task_id) == registered_tree_ids_.end())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Ignoring unknown task ID '%s'.",
                task_id.c_str()
            );
            publishStatus("IDLE [UNKNOWN TASK: " + task_id + "]");
            return;
        }

        if (tree_active_)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Replacing active task '%s' with '%s'.",
                active_task_.c_str(),
                task_id.c_str()
            );
            stopActiveTree(true);
        }

        pending_task_ = task_id;
        mode_request_time_ = std::chrono::steady_clock::now();
        publishMode(steelhead_interfaces::msg::ControlMode::AUTO);
        const std::string req_text = "REQUESTING AUTO: " + task_id;
        last_status_text_ = req_text;
        publishStatus(req_text);
        RCLCPP_INFO(
            this->get_logger(),
            "Requested AUTO mode to start task '%s'.",
            task_id.c_str()
        );
    }


    void MissionRunner::activeModeCallback(
        const steelhead_interfaces::msg::ControlMode::SharedPtr msg)
    {
        active_mode_ = msg->mode;
        has_active_mode_ = true;

        if (tree_active_ && active_mode_ != steelhead_interfaces::msg::ControlMode::AUTO)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Preempting task '%s' because active mode changed to %u.",
                active_task_.c_str(),
                static_cast<unsigned>(active_mode_)
            );
            pending_task_.clear();
            stopActiveTree(true);
        }
    }


    bool MissionRunner::startTaskTree(const std::string & task_id)
    {
        groot_publisher_.reset();
        cout_logger_.reset();

        try
        {
            tree_ = factory_.createTree(task_id);
        }
        catch (const std::exception & ex)
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Failed to create tree '%s': %s",
                task_id.c_str(),
                ex.what()
            );
            return false;
        }

        cout_logger_ = std::make_unique<BT::StdCoutLogger>(tree_);
        if (groot_port_ > 0)
        {
            try
            {
                groot_publisher_ = std::make_unique<BT::Groot2Publisher>(
                    tree_, static_cast<unsigned>(groot_port_)
                );
            }
            catch (const std::exception & ex)
            {
                RCLCPP_WARN(
                    this->get_logger(),
                    "Could not start Groot2Publisher on port %d: %s",
                    groot_port_,
                    ex.what()
                );
            }
        }

        active_task_ = task_id;
        tree_active_ = true;
        last_status_text_.clear();
        RCLCPP_INFO(
            this->get_logger(),
            "Started reactive task '%s'.",
            task_id.c_str()
        );
        return true;
    }


    void MissionRunner::stopActiveTree(bool preempted)
    {
        if (tree_active_)
        {
            tree_.haltTree();
        }
        groot_publisher_.reset();
        cout_logger_.reset();
        tree_ = BT::Tree();
        tree_active_ = false;
        active_task_.clear();
        publishZeroWrench();

        if (preempted)
        {
            last_status_text_ = "IDLE [PREEMPTED]";
            publishStatus(last_status_text_);
        }
    }


    void MissionRunner::publishMode(uint8_t mode)
    {
        if (!mode_pub_)
        {
            return;
        }
        auto msg = steelhead_interfaces::msg::ControlMode();
        msg.mode = mode;
        mode_pub_->publish(msg);
    }


    std::string MissionRunner::formatActiveStatus(BT::NodeStatus root_status) const
    {
        if (root_status == BT::NodeStatus::SUCCESS)
        {
            return "DONE [SUCCESS]";
        }
        if (root_status == BT::NodeStatus::FAILURE)
        {
            return "ABORTED [FAILURE]";
        }

        std::vector<std::string> active_leaves;
        for (const auto & subtree : tree_.subtrees)
        {
            for (const auto & node : subtree->nodes)
            {
                if (node->type() == BT::NodeType::ACTION &&
                    node->status() == BT::NodeStatus::RUNNING)
                {
                    if (node->name() != node->registrationName())
                    {
                        active_leaves.push_back(
                            node->name() + " (" + node->registrationName() + ")"
                        );
                    }
                    else
                    {
                        active_leaves.push_back(node->name());
                    }
                }
            }
        }

        if (active_leaves.empty())
        {
            return "RUNNING";
        }

        std::ostringstream oss;
        oss << "RUNNING: ";
        for (size_t i = 0; i < active_leaves.size(); ++i)
        {
            if (i > 0)
            {
                oss << ", ";
            }
            oss << active_leaves[i];
        }
        return oss.str();
    }


    void MissionRunner::publishStatus(const std::string & status_text)
    {
        auto msg = std_msgs::msg::String();
        msg.data = status_text;
        state_pub_->publish(msg);
    }


    // TODO: This is tightly coupled with the hoveradjustment node, which needs
    // a zero publish. Remove when reworking the hoveradjument node.
    void MissionRunner::publishZeroWrench()
    {
        auto zero = steelhead_interfaces::msg::HoverAdjustment();
        zero.type = steelhead_interfaces::msg::HoverAdjustment::PARTIAL;
        hover_adjust_pub_->publish(zero);
    }


} // namespace mission


int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto runner = std::make_shared<mission::MissionRunner>();
    int exit_code = runner->run();
    rclcpp::shutdown();
    return exit_code;
}
