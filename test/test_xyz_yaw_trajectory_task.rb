# frozen_string_literal: true

require "minitest/spec"
require "orocos/test/component"
require "minitest/autorun"

describe "auv_control::XYZYawTrajectoryTask" do
    include Orocos::Test::Component
    start "task", "auv_control::XYZYawTrajectoryTask" => "task"
    writer "task", "cmd_in", attr_name: "cmd_in"
    writer "task", "pose_samples", attr_name: "pose_samples"
    writer "task", "velocity_samples", attr_name: "velocity_samples"
    reader "task", "cmd_out", attr_name: "cmd_out"
    reader "task", "controller_state", attr_name: "controller_state"

    def make_linear_spline(v0, v1, t0 = 0.0, t1 = 4.0)
        slope = (v1 - v0) / (t1 - t0)
        SISL::Spline.interpolate(
            [[v0], [slope], [v1], [slope]],
            [t0, t1],
            %i[ORDINARY_POINT DERIVATIVE_TO_PRIOR ORDINARY_POINT DERIVATIVE_TO_PRIOR]
        )
    end

    def make_trajectory(ref_time, t0: 0.0, t1: 4.0, x: [0.0, 4.0], y: [0.0, 0.0],
                        z: [0.0, 0.0], yaw: [0.0, 0.0])
        Types.rov_snake_trajectory.Trajectory.new(
            reference_time: ref_time,
            id: 1,
            xy: [
                make_linear_spline(x[0], x[1], t0, t1),
                make_linear_spline(y[0], y[1], t0, t1)
            ],
            z: make_linear_spline(z[0], z[1], t0, t1),
            heading: make_linear_spline(yaw[0], yaw[1], t0, t1)
        )
    end

    def make_axis_config(p_gain: 1.0, max_corr: 0.5, vel_k: 10.0)
        cfg = Types.rov_control.XYZYawTrajectoryAxisConfig.new
        cfg.position_p_gain = p_gain
        cfg.max_velocity_correction = max_corr
        cfg.velocity_pid.K = vel_k
        cfg.velocity_pid.Ts = 0.01
        cfg.velocity_pid.B = 1.0
        cfg.velocity_pid.Tt = -1.0
        cfg.velocity_pid.YMin = -100.0
        cfg.velocity_pid.YMax = 100.0
        cfg
    end

    def configure_and_start_task
        cfg = task.config
        cfg.x = make_axis_config
        cfg.y = make_axis_config
        cfg.z = make_axis_config
        cfg.yaw = make_axis_config(vel_k: 5.0)
        cfg.xy_end_tolerance = 0.2
        cfg.z_end_tolerance = 0.1
        cfg.yaw_end_tolerance = 0.1
        task.config = cfg
        task.configure
        task.start
    end

    def write_pose_and_velocity(time, pos: [0.0, 0.0, 0.0], yaw: 0.0,
                                vel: [0.0, 0.0, 0.0], yaw_rate: 0.0)
        pose = task.pose_samples.new_sample
        pose.time = time
        pose.position = Eigen::Vector3.new(*pos)
        pose.orientation = Eigen::Quaternion.from_euler(
            Eigen::Vector3.new(yaw, 0.0, 0.0), 2, 1, 0
        )

        velocity = task.velocity_samples.new_sample
        velocity.time = time
        velocity.velocity = Eigen::Vector3.new(*vel)
        velocity.angular_velocity = Eigen::Vector3.new(0.0, 0.0, yaw_rate)

        pose_samples.write(pose)
        velocity_samples.write(velocity)
    end

    it "stays in BEFORE_START before trajectory start without emitting cmd_out" do
        configure_and_start_task

        ref_time = Time.at(1000)
        cmd_in.write(make_trajectory(ref_time, t0: 1.0, t1: 4.0))
        write_pose_and_velocity(ref_time + 0.5)

        assert_state_change(task) { |s| s == :BEFORE_START }
        assert_nil cmd_out.read_new
    end

    it "transitions to FOLLOWING and emits valid 4-DOF LinearAngular6DCommand" do
        configure_and_start_task

        ref_time = Time.at(1000)
        cmd_in.write(make_trajectory(ref_time, t0: 0.0, t1: 4.0, x: [0.0, 4.0]))
        # pos and vel errors are zero
        write_pose_and_velocity(ref_time + 2.0, pos: [2.0, 0.0, 0.0], vel: [1.0, 0.0, 0.0])

        assert_state_change(task) { |s| s == :FOLLOWING }
        sample = assert_has_one_new_sample(cmd_out)

        assert_in_delta 0.0, sample.linear.x, 1e-4
        assert_in_delta 0.0, sample.linear.y, 1e-4
        assert_in_delta 0.0, sample.linear.z, 1e-4
        assert sample.angular.x.nan?
        assert sample.angular.y.nan?
        assert_in_delta 0.0, sample.angular.z, 1e-4

        state_sample = assert_has_one_new_sample(controller_state)
        assert_equal :FOLLOWING, state_sample.state
    end

    it "transitions to REACHED_THE_END after end_time when within tolerances" do
        configure_and_start_task

        ref_time = Time.at(1000)
        cmd_in.write(make_trajectory(ref_time, t0: 0.0, t1: 4.0, x: [0.0, 4.0]))
        write_pose_and_velocity(ref_time + 5.0, pos: [4.05, 0.05, 0.0], yaw: 0.02)

        assert_state_change(task) { |s| s == :REACHED_THE_END }
    end
end
