/* Generated from orogen/lib/orogen/templates/tasks/Task.cpp */

#include "XYZYawTrajectoryTask.hpp"
#include <base/Pose.hpp>

using namespace auv_control;

XYZYawTrajectoryTask::States XYZYawTrajectoryTask::convertState(
    rov_control::XYZYawTrajectoryState::State controller_state)
{
    switch (controller_state) {
        case rov_control::XYZYawTrajectoryState::BEFORE_START:
            return XYZYawTrajectoryTask::BEFORE_START;
        case rov_control::XYZYawTrajectoryState::FOLLOWING:
            return XYZYawTrajectoryTask::FOLLOWING;
        case rov_control::XYZYawTrajectoryState::REACHED_THE_END:
            return XYZYawTrajectoryTask::REACHED_THE_END;
    }
    throw std::invalid_argument("invalid controller state");
}

XYZYawTrajectoryTask::XYZYawTrajectoryTask(std::string const& name)
    : XYZYawTrajectoryTaskBase(name)
{
}

XYZYawTrajectoryTask::~XYZYawTrajectoryTask()
{
}

bool XYZYawTrajectoryTask::configureHook()
{
    if (! XYZYawTrajectoryTaskBase::configureHook())
        return false;
    return true;
}

bool XYZYawTrajectoryTask::startHook()
{
    if (! XYZYawTrajectoryTaskBase::startHook())
        return false;

    m_controller = rov_control::XYZYawTrajectoryController(_config.get());
    m_trajectory = rov_snake_trajectory::Trajectory();
    return true;
}

void XYZYawTrajectoryTask::updateTaskState(
    rov_control::XYZYawTrajectoryState::State const& controller_state)
{
    States const task_state = convertState(controller_state);
    if (state() != task_state) {
        state(task_state);
    }
}

void XYZYawTrajectoryTask::updateHook()
{
    XYZYawTrajectoryTaskBase::updateHook();

    if (_cmd_in.read(m_trajectory, false) == RTT::NoData)
        return;

    base::samples::RigidBodyState rov2nwu_position;
    if (_pose_samples.read(rov2nwu_position) == RTT::NoData)
        return;

    base::samples::RigidBodyState rov2nwu_linear_velocity;
    if (_velocity_samples.read(rov2nwu_linear_velocity, false) != RTT::NewData)
        return;

    if (!rov2nwu_position.hasValidPosition() || !rov2nwu_position.hasValidOrientation() ||
        !rov2nwu_linear_velocity.hasValidVelocity() || !rov2nwu_linear_velocity.hasValidAngularVelocity()) {
        return;
    }

    auto const cmd = m_controller.evaluate(
        m_trajectory,
        rov2nwu_linear_velocity.time,
        rov2nwu_position.position,
        rov2nwu_linear_velocity.velocity,
        base::Angle::fromRad(base::getYaw(rov2nwu_position.orientation)),
        rov2nwu_linear_velocity.angular_velocity.z());

    auto const& controller_state = m_controller.getState();

    updateTaskState(controller_state.state);

    if (controller_state.state != rov_control::XYZYawTrajectoryState::BEFORE_START) {
        _cmd_out.write(cmd);
        _controller_state.write(controller_state);
    }
}
void XYZYawTrajectoryTask::errorHook()
{
    XYZYawTrajectoryTaskBase::errorHook();
}
void XYZYawTrajectoryTask::stopHook()
{
    XYZYawTrajectoryTaskBase::stopHook();
}
void XYZYawTrajectoryTask::cleanupHook()
{
    XYZYawTrajectoryTaskBase::cleanupHook();
}
