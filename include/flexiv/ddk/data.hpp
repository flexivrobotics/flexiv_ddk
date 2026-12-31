/**
 * @file data.hpp
 * @brief Header file containing various data structs.
 * @copyright Copyright (C) 2016-2026 Flexiv Ltd. All Rights Reserved.
 */

#ifndef FLEXIV_DDK_DATA_HPP_
#define FLEXIV_DDK_DATA_HPP_

#include <array>
#include <ostream>
#include <string>
#include <type_traits>
#include <vector>
#include <variant>
#include <map>

#include "export.hpp"

namespace flexiv {
namespace ddk {

/** Robot Cartesian-space degrees of freedom \f$ m \f$ */
constexpr size_t kCartDoF = 6;

/** Joint-space degrees of freedom of a single robot arm */
constexpr size_t kSerialJointDoF = 7;

/** Size of pose array (3 position + 4 quaternion) */
constexpr size_t kPoseSize = 7;

/** Number of digital IO ports, ordered as: 16 on the control box, then the M8 connector of each
 * wrist (2 ports * maximum 2 wrists), then the pogo pin connector of each wrist (2 ports * maximum
 * 2 wrists)  */
constexpr size_t kIOPorts = 16 + 2 * 2 + 2 * 2;

/** Maximum number of external axes */
constexpr size_t kMaxExtAxes = 6;

/**
 * @brief All possible joint groups of the robot.
 */
enum class JointGroup
{
    UNKNOWN = -1, ///< Unknown group
    ALL = 0,      ///< The full system, including all actuated joints
    ARMS = 2,     ///< The dual arms as a whole, or the same joints as ARM_1 on single-arm robots
    ARM_1 = 3,    ///< The 1st single arm in a dual-arm robot or the only arm in a single-arm robot
    ARM_2 = 4,    ///< The 2nd single arm in a dual-arm robot, not applicable to single-arm robots
    EXT_AXIS = 5, ///< External axis(es) for workspace extension

    FIRST = ALL,
    LAST = EXT_AXIS,
};

/** Map JointGroup enums to strings */
inline const std::map<JointGroup, std::string> kJointGroupNames {
    {JointGroup::UNKNOWN, "UNKNOWN"},
    {JointGroup::ALL, "ALL"},
    {JointGroup::ARMS, "ARMS"},
    {JointGroup::ARM_1, "ARM_1"},
    {JointGroup::ARM_2, "ARM_2"},
    {JointGroup::EXT_AXIS, "EXT_AXIS"},
};

/**
 * @struct RobotStates
 * @brief Robot states data in joint and Cartesian space for a joint group.
 */
struct RobotStates
{
    /** Current time since epoch of the robot system. The pair consists of {seconds since epoch,
     * nanoseconds since last full second} */
    std::pair<int, int> timestamp = {};

    /**
     * Measured joint positions from the link-side encoder: \f$ q \in \mathbb{R}^{n \times 1} \f$.
     * This is the direct measurement of joint positions.
     * Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> q = {};

    /**
     * Measured joint positions from the motor-side encoder: \f$ \theta \in \mathbb{R}^{n \times 1}
     * \f$. This is the indirect measurement of joint positions. \f$ \theta = q + \Delta \f$, where
     * \f$ \Delta \f$ is the joint's internal deflection between motor and link.
     * Unit: \f$ [rad] \f$ for rotary joints or \f$ [m] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \theta = q \f$.
     */
    std::vector<double> theta = {};

    /**
     * Measured joint velocities from the link-side encoder: \f$ \dot{q} \in \mathbb{R}^{n \times
     * 1} \f$. This is the direct but more noisy measurement of joint velocities.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dq = {};

    /**
     * Measured joint velocities from the motor-side encoder: \f$ \dot{\theta} \in \mathbb{R}^{n
     * \times 1} \f$. This is the indirect but less noisy measurement of joint velocities.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     * @note If a joint has only one encoder, then \f$ \dot{\theta} = \dot{q} \f$.
     */
    std::vector<double> dtheta = {};

    /**
     * Measured joint torques: \f$ \tau \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for
     * rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau = {};

    /**
     * Numerical derivative of measured joint torques: \f$ \dot{\tau} \in \mathbb{R}^{n \times 1}
     * \f$. Unit: \f$ [Nm/s] \f$ for rotary joints or \f$ [N/s] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_dot = {};

    /**
     * Estimated external joint torques: \f$ \hat \tau_{ext} \in \mathbb{R}^{n \times 1} \f$.
     * Produced by any external contact (with robot body or end-effector) that does not belong to
     * the known robot model. Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_ext = {};

    /**
     * Estimated interaction joint torques: \f$ \hat \tau_{int} \in \mathbb{R}^{n \times 1} \f$.
     * Produced by any interaction forces at the TCP.
     * Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear joints.
     * @note If a joint has no torque measurement, the corresponding value will be 0.
     */
    std::vector<double> tau_interact = {};

    /**
     * Measured joint temperatures: \f$ temp \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [°C] \f$.
     * @note If a joint has no temperature measurement, the corresponding value will be 0.
     */
    std::vector<double> temperature = {};

    /**
     * Measured flange pose w.r.t. world frame: \f$ ^{O}T_{flange} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> flange_pose = {};

    /**
     * Measured TCP pose w.r.t. world frame: \f$ ^{O}T_{TCP} \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]:[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose = {};

    /**
     * Measured TCP twist w.r.t. world frame: \f$ ^{O}\dot{X} \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_twist = {};

    /**
     * Measured or estimated external wrench applied on TCP w.r.t. world frame: \f$ ^{O}F_{ext} \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench = {};

    /**
     * Measured or estimated external wrench applied on TCP w.r.t. local frame: \f$ ^{TCP}F_{ext}
     * \in \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench_local = {};

    /**
     * Unfiltered tcp_wrench. The data is more noisy but has no filter latency.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_tcp_wrench = {};

    /**
     * Unfiltered tcp_wrench_local. The data is more noisy but has no filter latency.
     * Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_tcp_wrench_local = {};

    /**
     * Raw reading from the force-torque (FT) sensor w.r.t. flange frame: \f$ ^{flange}F_{raw} \in
     * \mathbb{R}^{6 \times 1} \f$. The value is 0 if no FT sensor is installed. Consists of \f$
     * \mathbb{R}^{3 \times 1} \f$ force and \f$ \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y,
     * f_z, m_x, m_y, m_z]^T \f$. Unit: \f$ [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> raw_ft_sensor = {};
};

/**
 * @struct RobotActions
 * @brief Robot actions data in joint and Cartesian space for a joint group.
 */
struct RobotActions
{
    /** Current time since epoch of the robot system. The pair consists of {seconds since epoch,
     * nanoseconds since last full second} */
    std::pair<int, int> timestamp = {};

    /**
     * Desired joint positions: \f$ q_d \in \mathbb{R}^{n \times 1} \f$. Unit: \f$ [rad] \f$ for
     * rotary joints or \f$ [m] \f$ for linear joints.
     */
    std::vector<double> q_d = {};

    /**
     * Desired joint velocities: \f$ \dot{q}_d \in \mathbb{R}^{n \times 1} \f$.
     * Unit: \f$ [rad/s] \f$ for rotary joints or \f$ [m/s] \f$ for linear joints.
     */
    std::vector<double> dq_d = {};

    /**
     * Desired joint torques excluding the compensation of nonlinear dynamics: \f$ \tau_d \in
     * \mathbb{R}^{n \times 1} \f$. Unit: \f$ [Nm] \f$ for rotary joints or \f$ [N] \f$ for linear
     * joints.
     * @note Nonlinear dynamics include: gravity, centrifugal, and Coriolis. If the robot is static,
     * tau_d will be zeros.
     * @note If a joint has no torque control capability, the corresponding value will be 0.
     */
    std::vector<double> tau_d = {};

    /**
     * Desired TCP pose w.r.t. world frame: \f$ {^{O}T_{TCP}}_d \in \mathbb{R}^{7 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ position and \f$ \mathbb{R}^{4 \times 1} \f$
     * quaternion: \f$ [x, y, z, q_w, q_x, q_y, q_z]^T \f$. Unit: \f$ [m]~[] \f$.
     */
    std::array<double, kPoseSize> tcp_pose_d = {};

    /**
     * Desired TCP twist w.r.t. world frame: \f$ {^{O}\dot{X}}_d \in \mathbb{R}^{6 \times 1} \f$.
     * Consists of \f$ \mathbb{R}^{3 \times 1} \f$ linear velocity and \f$ \mathbb{R}^{3 \times 1}
     * \f$ angular velocity: \f$ [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T \f$. Unit: \f$
     * [m/s]:[rad/s] \f$.
     */
    std::array<double, kCartDoF> tcp_twist_d = {};

    /**
     * Desired TCP wrench w.r.t. the current force control frame: \f$ {^{ctrl}F_{ext}}_d \in
     * \mathbb{R}^{6 \times 1} \f$. Consists of \f$ \mathbb{R}^{3 \times 1} \f$ force and \f$
     * \mathbb{R}^{3 \times 1} \f$ moment: \f$ [f_x, f_y, f_z, m_x, m_y, m_z]^T \f$. Unit: \f$
     * [N]:[Nm] \f$.
     */
    std::array<double, kCartDoF> tcp_wrench_d = {};
};

/**
 * @struct JPos
 * @brief Data structure representing the customized data type "JPOS" in Flexiv Elements.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when receiving "JPOS" data type from the robot.
 */
struct DDK_API JPos
{
    /** Default constructor */
    JPos() = default;

    /**
     * @brief Custom constructor.
     * @param[in] q_a Sets struct member [q_a].
     * @param[in] q_e Sets struct member [q_e]. Leave empty if there's no external axis.
     */
    JPos(const std::array<double, kSerialJointDoF>& q_a,
        const std::array<double, kMaxExtAxes>& q_e = {})
    : q_a(q_a)
    , q_e(q_e)
    {
    }

    /** Joint positions of the robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a = {};

    /** Joint positions of the external axes. Unit: [degree] for rotary joints or [m] for linear
     * joints
     * @note If the number of external axes \f$ n_e < kMaxExtAxes \f$, the first \f$ n_e \f$
     * elements are set and the rest are 0. */
    std::array<double, kMaxExtAxes> q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct DJPos
 * @brief Data structure representing the customized data type "DJPOS" in Flexiv Elements, which is
 * the dual-arm version of "JPOS".
 * @note Only applicable to dual-arm robots. Both arms share the same set of external axes.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements.
 */
struct DDK_API DJPos
{
    /** Default constructor */
    DJPos() = default;

    /**
     * @brief Custom constructor.
     * @param[in] q_a1 Sets struct member [q_a1].
     * @param[in] q_a2 Sets struct member [q_a2].
     * @param[in] q_e Sets struct member [q_e]. Leave empty if there's no external axis.
     */
    DJPos(const std::array<double, kSerialJointDoF>& q_a1,
        const std::array<double, kSerialJointDoF>& q_a2,
        const std::array<double, kMaxExtAxes>& q_e = {})
    : q_a1(q_a1)
    , q_a2(q_a2)
    , q_e(q_e)
    {
    }

    /** Joint positions of the 1st robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a1 = {};

    /** Joint positions of the 2nd robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> q_a2 = {};

    /** Joint positions of the external axes shared by both arms. Unit: [degree] for rotary joints
     * or [m] for linear joints */
    std::array<double, kMaxExtAxes> q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct Coord
 * @brief Data structure representing the customized data type "COORD" in Flexiv Elements.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements. The
 * conversion is automatically done when receiving "COORD" data type from the robot.
 */
struct DDK_API Coord
{
    /** Default constructor */
    Coord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     * @param[in] ref_frame Sets struct member [ref_frame].
     * @param[in] ref_q_a Sets struct member [ref_q_a].
     * @param[in] ref_q_e Sets struct member [ref_q_e].
     */
    Coord(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation,
        const std::array<std::string, 2>& ref_frame,
        const std::array<double, kSerialJointDoF>& ref_q_a = {},
        const std::array<double, kMaxExtAxes>& ref_q_e = {})
    : position(position)
    , orientation(orientation)
    , ref_frame(ref_frame)
    , ref_q_a(ref_q_a)
    , ref_q_e(ref_q_e)
    {
    }

    /** Position in [ref_frame]. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation in terms of Euler angles ZYX in [x, y, z] order in [ref_frame]. Unit: [degree]
     */
    std::array<double, kCartDoF / 2> orientation = {};

    /** Name of the reference frame "root::branch" represented as {"root", "branch"}, e.g.
     * {"WORLD", "WORLD_ORIGIN"} */
    std::array<std::string, 2> ref_frame = {};

    /** Reference joint positions of the robot arm. Unit: [degree] */
    std::array<double, kSerialJointDoF> ref_q_a = {};

    /** Reference joint positions of the external axes. Unit: [degree] for rotary joints or [m] for
     * linear joints */
    std::array<double, kMaxExtAxes> ref_q_e = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct DCoord
 * @brief Data structure representing the customized data type "DCOORD" in Flexiv Elements, which is
 * the dual-arm version of "COORD". Each arm holds an independent Coord.
 * @note Only applicable to dual-arm robots.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements.
 */
struct DDK_API DCoord
{
    /** Default constructor */
    DCoord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] arm1 Sets struct member [arm1].
     * @param[in] arm2 Sets struct member [arm2].
     */
    DCoord(const Coord& arm1, const Coord& arm2)
    : arm1(arm1)
    , arm2(arm2)
    {
    }

    /** Target coordinate of the 1st robot arm */
    Coord arm1 = {};

    /** Target coordinate of the 2nd robot arm */
    Coord arm2 = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct OCoord
 * @brief Data structure representing the customized data type "OCOORD" in Flexiv Elements: the pose
 * of the object that is co-manipulated by both arms, plus the reference joint positions of both
 * arms.
 * @note Only applicable to dual-arm robots.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements.
 */
struct DDK_API OCoord
{
    /** Default constructor */
    OCoord() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     * @param[in] ref_frame Sets struct member [ref_frame].
     * @param[in] ref_q Sets struct member [ref_q].
     */
    OCoord(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation,
        const std::array<std::string, 2>& ref_frame, const DJPos& ref_q = {})
    : position(position)
    , orientation(orientation)
    , ref_frame(ref_frame)
    , ref_q(ref_q)
    {
    }

    /** Position of the object in [ref_frame]. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation of the object in terms of Euler angles in [ref_frame]. Unit: [degree] */
    std::array<double, kCartDoF / 2> orientation = {};

    /** Name of the reference frame "root::branch" represented as {"root", "branch"} */
    std::array<std::string, 2> ref_frame = {};

    /** Reference joint positions of both robot arms and the shared external axes */
    DJPos ref_q = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @struct Pose
 * @brief Data structure representing the data type "POSE" in Flexiv Elements: a position and an
 * orientation, without the reference frame and reference joint positions of a Coord.
 * @note Not to be confused with the poses of kPoseSize elements, e.g. RobotStates::tcp_pose,
 * whose orientation is a quaternion.
 * @warning Here [m] is used as the unit of length, whereas [mm] is used in Flexiv Elements.
 */
struct DDK_API Pose
{
    /** Default constructor */
    Pose() = default;

    /**
     * @brief Custom constructor.
     * @param[in] position Sets struct member [position].
     * @param[in] orientation Sets struct member [orientation].
     */
    Pose(const std::array<double, kCartDoF / 2>& position,
        const std::array<double, kCartDoF / 2>& orientation)
    : position(position)
    , orientation(orientation)
    {
    }

    /** Position. Unit: [m] */
    std::array<double, kCartDoF / 2> position = {};

    /** Orientation in terms of Euler angles ZYX in [x, y, z] order, the same as Coord::orientation.
     * Unit: [degree] */
    std::array<double, kCartDoF / 2> orientation = {};

    /** String representation of all data in the struct, separated by space */
    std::string str() const;
};

/**
 * @brief Alias of the variant that holds all possible types of data exchanged with Flexiv robots.
 * Each alternative corresponds to a data type of Flexiv Elements:
 * - int: "INT"
 * - bool: "BOOL"
 * - double: "DOUBLE"
 * - std::string: "STRING" and the other text-based types
 * - ddk::JPos, ddk::Coord, ddk::DJPos, ddk::DCoord, ddk::OCoord, ddk::Pose: "JPOS", "COORD",
 *   "DJPOS", "DCOORD", "OCOORD", "POSE"
 * - std::array<int, N>: "VEC_2i", "VEC_3i", "VEC_6i"
 * - std::array<double, N>: "VEC_2d", "VEC_3d", "VEC_4d", "VEC_6d", "VEC_7d"
 * - std::vector of any of the above: the "ARRAY_" version of that type
 */
using FlexivDataTypes = std::variant<int, bool, double, std::string, ddk::JPos, ddk::Coord,
    ddk::DJPos, ddk::DCoord, ddk::OCoord, std::vector<int>, std::vector<bool>, std::vector<double>,
    std::vector<std::string>, std::vector<ddk::JPos>, std::vector<ddk::Coord>,
    std::vector<ddk::DJPos>, std::vector<ddk::DCoord>, std::vector<ddk::OCoord>, ddk::Pose,
    std::array<int, 2>, std::array<int, 3>, std::array<int, 6>, std::array<double, 2>,
    std::array<double, 3>, std::array<double, 4>, std::array<double, 6>, std::array<double, 7>,
    std::vector<ddk::Pose>, std::vector<std::array<int, 2>>, std::vector<std::array<int, 3>>,
    std::vector<std::array<int, 6>>, std::vector<std::array<double, 2>>,
    std::vector<std::array<double, 3>>, std::vector<std::array<double, 4>>,
    std::vector<std::array<double, 6>>, std::vector<std::array<double, 7>>>;

// The converting constructor of std::variant is noexcept exactly when the alternative it picks is
// nothrow constructible from the argument. That holds for bool but not for std::string, so this
// fails with a standard library that predates P0608R3 and would turn a string literal into bool
static_assert(!std::is_nothrow_constructible_v<FlexivDataTypes, const char*>,
    "This standard library converts a string literal to the bool alternative of "
    "flexiv::ddk::FlexivDataTypes instead of std::string, use a newer compiler");

/** Alias kept for backward compatibility, see FlexivDataTypes */
using FlexivPrimitiveStatesType = FlexivDataTypes;

/**
 * @struct PrimitiveStates
 * @brief States data of a primitive.
 * @see Client::primitive_states().
 */
struct PrimitiveStates
{
    /** Name of the currently running primitive */
    std::string pt_name = {};

    /** Names and corresponding values of this primitive's states, in the data type the robot
     * holds, see FlexivDataTypes. For example:
     * {{"reachedTarget", true}, {"timePeriod", 5.6}, {"forceOffset", {0.1, 0.2, -1.3}}}.
     * @note "BOOL" states such as "reachedTarget" are bool, use std::get<bool>() or
     * utility::PrimitiveStateTrue() to read them.
     */
    std::map<std::string, FlexivDataTypes> names_and_values = {};

    /** Number of times the currently running primitive has been executed since the robot booted.
     * The robot increments this count at the moment it starts executing the primitive, so a change
     * of the {pt_name, exe_count} pair marks the start of a newly commanded primitive, even when
     * the same primitive is commanded repeatedly. For a primitive running inside a plan, the count
     * is since the plan was started */
    int exe_count = {};
};

/**
 * @struct PlanInfo
 * @brief Data structure containing information of the on-going primitive/plan.
 */
struct PlanInfo
{
    /** Current primitive name. This and the other node fields below are formatted per arm as
     * "<arm>:<value>," for every arm, with lowercase arm names and a trailing comma, e.g.
     * "arm_1:MoveL,arm_2:MoveJ,". The same format is used on single-arm robots, e.g.
     * "arm_1:MoveL," */
    std::string pt_name = {};

    /** Current node name, formatted per arm like [pt_name] */
    std::string node_name = {};

    /** Current node path, formatted per arm like [pt_name] */
    std::string node_path = {};

    /** Current node path time period, formatted per arm like [pt_name] */
    std::string node_path_time_period = {};

    /** Current node path number, formatted per arm like [pt_name] */
    std::string node_path_number = {};

    /** Assigned plan name */
    std::string assigned_plan_name = {};

    /**
     * Percentage scale of the overall velocity of robot motions. Valid range: [0, 100]. 100 means
     * moving with 100% of the specified motion velocity, and 0 means not moving at all.
     * @note Only reflects the actual scale while a plan is running, reads 100 otherwise.
     */
    unsigned int velocity_scale = {};

    /** Waiting for user signal to step the breakpoint */
    bool waiting_for_step = {};
};
/**
 * @brief Operator overloading to out stream all members of RobotStates in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_states RobotStates data structure to out stream.
 * @return Updated ostream instance.
 */
DDK_API std::ostream& operator<<(std::ostream& ostream, const RobotStates& robot_states);

/**
 * @brief Operator overloading to out stream all members of RobotActions in JSON format.
 * @param[in] ostream Ostream instance.
 * @param[in] robot_actions RobotActions data structure to out stream.
 * @return Updated ostream instance.
 */
DDK_API std::ostream& operator<<(std::ostream& ostream, const RobotActions& robot_actions);
/**
 * @brief Operator overloading to out stream all plan info in JSON format:
 * {"info_1": [val1,val2,val3,...], "info_2": [val1,val2,val3,...], ...}.
 * @param[in] ostream Ostream instance.
 * @param[in] plan_info PlanInfo data structure to out stream.
 * @return Updated ostream instance.
 */
DDK_API std::ostream& operator<<(std::ostream& ostream, const PlanInfo& plan_info);

/**
 * @brief Operator overloading to out stream configuration_score in JSON format:
 * {"info_1": [val1,val2,val3,...], "info_2": [val1,val2,val3,...], ...}.
 * @param ostream Ostream instance.
 * @param configuration_score configuration_score data structure to out stream.
 * @return Updated ostream instance.
 */
DDK_API std::ostream& operator<<(std::ostream& ostream,
    const std::map<JointGroup, std::pair<double, double>>& configuration_score);

/**
 * @brief Provide custom std::ostream& operator<< for JointGroup
 * @param ostream Ostream instance.
 * @param group JointGroup data structure to out stream.
 * @return Updated ostream instance.
 */
DDK_API std::ostream& operator<<(std::ostream& ostream, const JointGroup& group);

/**
 * @brief Operator overloading to out stream a map of JointGroup to any data type in JSON format
 * @tparam T Type of the values in the map.
 * @param ostream Ostream instance.
 * @param map Map of JointGroup to any data type.
 * @return Updated ostream instance.
 */
// The instantiations for RobotStates and RobotActions are compiled into the library
template <typename T>
DDK_API std::ostream& operator<<(std::ostream& ostream, const std::map<JointGroup, T>& map);

} /* namespace ddk */
} /* namespace flexiv */

#endif /* FLEXIV_DDK_DATA_HPP_ */
