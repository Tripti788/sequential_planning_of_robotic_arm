import pybullet as p
import pybullet_data
import time
import math
import numpy as np

def get_movable_joints(robot_id):
    """Get all movable joints of the robot"""
    movable_joints = []
    num_joints = p.getNumJoints(robot_id)
    for i in range(num_joints):
        joint_info = p.getJointInfo(robot_id, i)
        joint_type = joint_info[2]
        if joint_type in [p.JOINT_REVOLUTE, p.JOINT_PRISMATIC]:
            movable_joints.append(i)
    return movable_joints

def initialize_robot_joints(robot_id, controllable_joints):
    """Initialize robot joints to a neutral position"""
    # Default joint positions for Franka Panda (approximately neutral pose)
    default_positions = [0, -0.785, 0, -2.356, 0, 1.571, 0.785]
    
    for i, joint_id in enumerate(controllable_joints[:7]):  # First 7 joints are arm joints
        if i < len(default_positions):
            p.resetJointState(robot_id, joint_id, default_positions[i])
    
    # Set gripper joints to open position
    if len(controllable_joints) > 7:
        for joint_id in controllable_joints[7:]:
            p.resetJointState(robot_id, joint_id, 0.04)  # Open gripper

def create_cups(cup_positions, cup_colors, cup_names):
    """Create colored cups at specified positions"""
    cup_ids = []
    for i, (pos, color, name) in enumerate(zip(cup_positions, cup_colors, cup_names)):
        # Create cup as a cylinder (more cup-like shape)
        cup_collision = p.createCollisionShape(p.GEOM_CYLINDER, radius=0.03, height=0.08)
        cup_visual = p.createVisualShape(p.GEOM_CYLINDER, radius=0.03, length=0.08, rgbaColor=color)
        
        cup_id = p.createMultiBody(
            baseMass=0.2,
            baseCollisionShapeIndex=cup_collision,
            baseVisualShapeIndex=cup_visual,
            basePosition=pos
        )
        cup_ids.append(cup_id)
        print(f"✅ Created {name} cup at {pos}")
    return cup_ids

# ========== SMOOTH PATH PLANNING ==========

def generate_smooth_path(start_pos, end_pos, steps=50, path_height=0.1):
    """
    Generate a smooth path between two 3D points using cubic Bezier curve
    Args:
        start_pos: [x, y, z] starting position
        end_pos: [x, y, z] ending position  
        steps: number of interpolation points
        path_height: additional height for the arc (makes path more curved)
    Returns:
        List of [x, y, z] waypoints
    """
    start = np.array(start_pos)
    end = np.array(end_pos)
    
    # Create control points for smooth curve
    mid_point = (start + end) / 2
    mid_point[2] += path_height  # Add height to create arc
    
    # Control points for cubic Bezier
    control_point1 = start + (mid_point - start) * 0.3
    control_point1[2] += path_height * 0.3
    
    control_point2 = end + (mid_point - end) * 0.3  
    control_point2[2] += path_height * 0.3
    
    path = []
    for i in range(steps + 1):
        t = i / steps
        
        # Cubic Bezier interpolation
        point = (1-t)**3 * start + \
                3*(1-t)**2*t * control_point1 + \
                3*(1-t)*t**2 * control_point2 + \
                t**3 * end
        
        path.append(point.tolist())
    
    return path

def move_along_path(path, steps_per_point=10):
    """
    Move the robot along a smooth path using inverse kinematics
    Args:
        path: List of [x, y, z] waypoints
        steps_per_point: Simulation steps per waypoint
    """
    orientation = p.getQuaternionFromEuler([math.pi, 0, 0])  # Tool pointing down
    
    print(f"  → Following smooth path with {len(path)} waypoints...")
    
    for i, (x, y, z) in enumerate(path):
        try:
            joint_angles = p.calculateInverseKinematics(robot_id, end_effector_index, [x, y, z], orientation)
            
            # Set joint targets
            for j in range(7):  # First 7 joints are arm joints
                p.setJointMotorControl2(robot_id, j, p.POSITION_CONTROL, joint_angles[j], force=50)
            
            # Execute movement
            for _ in range(steps_per_point):
                p.stepSimulation()
                time.sleep(1. / 240.)
            
            # Progress feedback every 10 waypoints
            if i % 10 == 0:
                current_pos = p.getLinkState(robot_id, end_effector_index)[0]
                distance = np.linalg.norm(np.array(current_pos) - np.array([x, y, z]))
                print(f"    Waypoint {i+1}/{len(path)}, distance: {distance:.3f}m")
                
        except Exception as e:
            print(f"❌ IK failed for waypoint {i}: {e}")
            continue
    
    # Final position check
    final_pos = p.getLinkState(robot_id, end_effector_index)[0]
    target_pos = path[-1]
    final_distance = np.linalg.norm(np.array(final_pos) - np.array(target_pos))
    print(f"    ✅ Path completed. Final distance: {final_distance:.3f}m")

def move_to_smooth(start_pos, end_pos, path_height=0.1):
    """
    Move smoothly from start to end position using curved path
    Args:
        start_pos: [x, y, z] starting position
        end_pos: [x, y, z] ending position
        path_height: height of the arc for smoother motion
    """
    path = generate_smooth_path(start_pos, end_pos, steps=30, path_height=path_height)
    move_along_path(path, steps_per_point=8)

# ========== ENVIRONMENT SETUP ==========

# ✅ Connect to PyBullet GUI
try:
    p.connect(p.GUI)
    p.setAdditionalSearchPath(pybullet_data.getDataPath())
    print("✅ Connected to PyBullet")
except Exception as e:
    print(f"❌ Failed to connect to PyBullet: {e}")
    exit(1)

# 🌍 Reset simulation and set gravity
p.resetSimulation()
p.setGravity(0, 0, -9.81)

# ✅ Load ground plane
plane_id = p.loadURDF("plane.urdf")

# ✅ Load Franka Panda robot
robot_id = p.loadURDF("franka_panda/panda.urdf", [0, 0, 0], useFixedBase=True)
print("✅ Robot loaded")

# ✅ Initialize robot joints
controllable_joints = get_movable_joints(robot_id)
initialize_robot_joints(robot_id, controllable_joints)

# ✅ Create collection area
collection_area_id = p.createMultiBody(
    baseMass=0,
    baseCollisionShapeIndex=p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.3, 0.6, 0.05]),
    baseVisualShapeIndex=p.createVisualShape(p.GEOM_BOX, halfExtents=[0.3, 0.6, 0.05], rgbaColor=[0.8, 0.7, 0.5, 1]),
    basePosition=[-0.4, 0, 0.05]
)
print("✅ Collection area created")

# ✅ Create cups
cup_positions = [[0.6, -0.2, 0.0], [0.6, 0.0, 0.0], [0.6, 0.2, 0.0]]
cup_colors = [[1, 0, 0, 1], [0, 1, 0, 1], [0, 0, 1, 1]]
cup_names = ["Red", "Green", "Blue"]
cup_ids = create_cups(cup_positions, cup_colors, cup_names)

print("🎯 Environment setup complete")

# Let the simulation settle
for _ in range(100):
    p.stepSimulation()
    time.sleep(1./240.)

# ========== PICK AND PLACE LOGIC ==========

end_effector_index = 11  # Franka's tool link

# 🧠 Gripper control
def control_gripper(open=True):
    """Control the gripper - open or close"""
    target = 0.04 if open else 0.0
    p.setJointMotorControl2(robot_id, 9, p.POSITION_CONTROL, target, force=50)
    p.setJointMotorControl2(robot_id, 10, p.POSITION_CONTROL, target, force=50)
    for _ in range(100): 
        p.stepSimulation()
        time.sleep(1. / 240.)

# Get current end effector position
def get_current_pos():
    """Get current end effector position"""
    return list(p.getLinkState(robot_id, end_effector_index)[0])

# ========== USER INPUT FOR CUP ORDER ==========

def get_cup_order():
    """Get the order of cups to collect from user input"""
    print("\n🎯 Cup Collection Order Setup")
    print("Available cups:")
    for i, (name, pos) in enumerate(zip(cup_names, cup_positions)):
        print(f"  {i+1}. {name} cup at position ({pos[0]}, {pos[1]}, {pos[2]})")
    
    while True:
        print("\nEnter the order you want to collect cups:")
        print("Options:")
        print("  - Type names: 'red green blue' or 'green blue red'")
        print("  - Type numbers: '1 2 3' or '2 3 1'")
        print("  - Type 'default' for original order (red, green, blue)")
        
        user_input = input("\nYour choice: ").strip().lower()
        
        if user_input == 'default':
            return list(range(3))  # [0, 1, 2] - original order
        
        # Try to parse as names
        if any(color in user_input for color in ['red', 'green', 'blue']):
            order = []
            words = user_input.split()
            for word in words:
                if 'red' in word:
                    order.append(0)
                elif 'green' in word:
                    order.append(1)
                elif 'blue' in word:
                    order.append(2)
            
            if len(order) == 3 and len(set(order)) == 3:
                return order
            else:
                print("❌ Please specify all three colors (red, green, blue)")
                continue
        
        # Try to parse as numbers
        try:
            numbers = [int(x) for x in user_input.split()]
            if len(numbers) == 3 and all(1 <= n <= 3 for n in numbers) and len(set(numbers)) == 3:
                return [n-1 for n in numbers]  # Convert to 0-indexed
            else:
                print("❌ Please enter three unique numbers between 1 and 3")
                continue
        except ValueError:
            print("❌ Invalid input. Please try again.")
            continue

# Get user's preferred order
cup_order = get_cup_order()

print(f"\n✅ Selected order: {[cup_names[i] for i in cup_order]}")
print("Press Enter to start the robot operation...")
input()

print("🚀 Starting pick and place operation with smooth paths...")

# Go to safe starting position first
print("🏠 Moving to safe starting position...")
start_pos = get_current_pos()
safe_pos = [0.3, 0.0, 0.4]
move_to_smooth(start_pos, safe_pos, path_height=0.2)

stack_x, stack_y = -0.6, -0.3  # Where to place (on collection area)
stack_height = 0.2  # Start height for stacking

# Open gripper initially
control_gripper(open=True)

for sequence_num, cup_index in enumerate(cup_order):
    x, y, z = cup_positions[cup_index]
    cup_name = cup_names[cup_index]
    print(f"\n🎯 Processing cup {sequence_num+1}/3: {cup_name} at ({x}, {y}, {z})")
    
    current_pos = get_current_pos()
    
    # 1. Move to safe position above cup area with smooth path
    print("  → Moving to safe position above cup area...")
    above_cup_pos = [x, y, z + 0.4]
    move_to_smooth(current_pos, above_cup_pos, path_height=0.15)
    
    # 2. Move directly above cup with smaller arc
    print("  → Moving directly above cup...")
    direct_above_pos = [x, y, z + 0.2]
    move_to_smooth(get_current_pos(), direct_above_pos, path_height=0.05)
    time.sleep(1)  # Pause to stabilize
    
    # 3. Descend in straight line (no arc needed for short distance)
    print("  → Descending to grasp...")
    grasp_pos = [x, y, z + 0.05]
    move_to_smooth(get_current_pos(), grasp_pos, path_height=0.02)
    
    print("  → Closing gripper...")
    control_gripper(open=False)
    time.sleep(1)  # Wait for gripper to close
    
    # 4. Lift up smoothly
    print("  → Lifting cup...")
    lift_pos = [x, y, z + 0.3]
    move_to_smooth(get_current_pos(), lift_pos, path_height=0.05)
    time.sleep(0.5)  # Pause to stabilize
    
    # 5. Move to intermediate position with high arc
    print("  → Moving to intermediate position...")
    intermediate_pos = [-0.3, -0.3, 0.4]
    move_to_smooth(get_current_pos(), intermediate_pos, path_height=0.2)
    time.sleep(0.5)  # Pause to stabilize
    
    # 6. Move to stack area with gentle arc
    print("  → Moving to collection area...")
    above_stack_pos = [stack_x, stack_y, 0.4]
    move_to_smooth(get_current_pos(), above_stack_pos, path_height=0.1)
    
    # 7. Lower to stack position
    print("  → Lowering to stack position...")
    stack_pos = [stack_x, stack_y, stack_height]
    move_to_smooth(get_current_pos(), stack_pos, path_height=0.05)
    
    # 8. Release
    print("  → Releasing cup...")
    control_gripper(open=True)
    time.sleep(2)  # Wait for release to complete
    
    # 9. Move away from stack smoothly
    print("  → Moving away from stack...")
    away_pos = [stack_x, stack_y, 0.5]
    move_to_smooth(get_current_pos(), away_pos, path_height=0.1)
    
    # 10. Return to center position with smooth path
    print("  → Returning to center position...")
    center_pos = [0.3, 0.0, 0.4]
    move_to_smooth(get_current_pos(), center_pos, path_height=0.2)
    
    # 11. Prepare for next cup
    stack_height += 0.03  # Increment height for next cup
    
    print(f"✅ Cup {sequence_num+1}/3: {cup_name} placed successfully!")
    
    # Small pause between cups
    print("  → Pausing before next cup...")
    for _ in range(50):
        p.stepSimulation()
        time.sleep(1./240.)

print("🎉 All cups stacked successfully with smooth paths!")

# Keep simulation running to see results
print("Press Ctrl+C to exit...")
try:
    while True:
        p.stepSimulation()
        time.sleep(1./240.)
except KeyboardInterrupt:
    print("👋 Exiting...")
    p.disconnect()