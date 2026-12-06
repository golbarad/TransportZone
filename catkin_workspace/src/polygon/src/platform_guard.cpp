#include <algorithm>
#include <cmath>
#include <memory>

#include <boost/weak_ptr.hpp>
#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo_msgs/SetModelState.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>

namespace gazebo
{
class PlatformGuard : public WorldPlugin
{
public:
    void Load(physics::WorldPtr world, sdf::ElementPtr config) override
    {
        world_ = world;
        radius_ = config->Get<double>("platform_radius");
        if (!ros::isInitialized() || !std::isfinite(radius_) || radius_ <= 0.0)
        {
            gzerr << "Platform guard requires ROS and a positive platform_radius\n";
            return;
        }
        node_.reset(new ros::NodeHandle());
        node_->setCallbackQueue(&queue_);
        service_ = node_->advertiseService("/platform/set_safe_state", &PlatformGuard::move, this);
        // Проверка и изменение позы выполняются вместе в потоке симуляции.
        update_ = event::Events::ConnectWorldUpdateBegin(
            [this](const common::UpdateInfo &) { queue_.callAvailable(ros::WallDuration(0)); });
    }

private:
    // Проверяем физические тела, включая звенья вложенных моделей. Метки без
    // collision не мешают движению, а добавленные через GUI модели видны сразу.
    static bool intersects(const physics::ModelPtr &model, const ignition::math::Vector3d &center,
                           double reach, double bottom, double top)
    {
        for (const auto &link : model->GetLinks())
        {
            for (const auto &collision : link->GetCollisions())
            {
                const auto bounds = collision->BoundingBox();
                if (bounds.Max().Z() <= bottom + 1e-6 || bounds.Min().Z() > top)
                    continue;
                const double dx = std::max({0.0, bounds.Min().X() - center.X(),
                                            center.X() - bounds.Max().X()});
                const double dy = std::max({0.0, bounds.Min().Y() - center.Y(),
                                            center.Y() - bounds.Max().Y()});
                if (std::hypot(dx, dy) <= reach)
                    return true;
            }
        }
        for (const auto &child : model->NestedModels())
            if (intersects(child, center, reach, bottom, top))
                return true;
        return false;
    }

    bool move(gazebo_msgs::SetModelState::Request &request,
              gazebo_msgs::SetModelState::Response &response)
    {
        const auto &state = request.model_state;
        const auto &p = state.pose.position;
        const auto &q = state.pose.orientation;
        response.success = false;
        if (state.model_name != "mobile_platform" || state.reference_frame != "world" ||
            !std::isfinite(p.x) || !std::isfinite(p.y) || p.z != 0.0 ||
            q.x != 0.0 || q.y != 0.0 || !std::isfinite(q.z) || !std::isfinite(q.w) ||
            (q.z == 0.0 && q.w == 0.0))
        {
            response.status_message = "Expected a planar mobile_platform pose in world";
            return true;
        }
        const auto world = world_.lock();
        const auto platform = world ? world->ModelByName(state.model_name) : physics::ModelPtr();
        if (!platform)
        {
            response.status_message = "mobile_platform is unavailable";
            return true;
        }

        const auto center = platform->WorldPose().Pos();
        const auto body = platform->BoundingBox();
        // Круг охватывает платформу при любом курсе и на всём шаге перемещения.
        const double reach = radius_ + std::hypot(p.x - center.X(), p.y - center.Y());
        const double bottom = body.Min().Z() + std::min(0.0, p.z - center.Z());
        const double top = body.Max().Z() + std::max(0.0, p.z - center.Z());
        for (const auto &other : world->Models())
        {
            if (other != platform && intersects(other, center, reach, bottom, top))
            {
                response.status_message = "Platform stopped near " + other->GetName();
                return true;
            }
        }
        platform->SetWorldPose(ignition::math::Pose3d(p.x, p.y, p.z, 0, 0, 2 * std::atan2(q.z, q.w)));
        response.success = true;
        return true;
    }

    boost::weak_ptr<physics::World> world_;
    double radius_ = 0.0;
    ros::CallbackQueue queue_;
    std::unique_ptr<ros::NodeHandle> node_;
    ros::ServiceServer service_;
    event::ConnectionPtr update_;
};

GZ_REGISTER_WORLD_PLUGIN(PlatformGuard)
}  // namespace gazebo
