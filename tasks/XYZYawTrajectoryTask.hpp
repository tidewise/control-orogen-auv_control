/* Generated from orogen/lib/orogen/templates/tasks/Task.hpp */

#ifndef AUV_CONTROL_XYZYAWTRAJECTORYTASK_TASK_HPP
#define AUV_CONTROL_XYZYAWTRAJECTORYTASK_TASK_HPP

#include "auv_control/XYZYawTrajectoryTaskBase.hpp"
#include <rov_control/XYZYawTrajectoryController.hpp>

namespace auv_control{


    class XYZYawTrajectoryTask : public XYZYawTrajectoryTaskBase
    {
    friend class XYZYawTrajectoryTaskBase;
    public:
        XYZYawTrajectoryTask(std::string const& name = "auv_control::XYZYawTrajectoryTask");

        ~XYZYawTrajectoryTask();

        bool configureHook();

        bool startHook();

        void updateHook();

        void errorHook();

        void stopHook();

        void cleanupHook();
    private:
        rov_control::XYZYawTrajectoryController m_controller;
        rov_snake_trajectory::Trajectory m_trajectory;

        States convertState(rov_control::XYZYawTrajectoryState::State controller_state);
        void updateTaskState(
            rov_control::XYZYawTrajectoryState::State const& controller_state);

    };
}

#endif

