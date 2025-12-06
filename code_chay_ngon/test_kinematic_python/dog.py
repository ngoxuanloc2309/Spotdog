import numpy as np
from numpy.linalg import inv, norm
from numpy import array, asarray, matrix
from math import atan, pi, radians, cos, sin, asin, acos, degrees
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.animation import FuncAnimation

# ==================== UTILITY FUNCTIONS ====================

def point_to_rad(p1, p2):
    if (p1 > 0 and p2 >= 0): return atan(p2/(p1))
    elif (p1 == 0 and p2 >= 0): return pi/2
    elif (p1 < 0 and p2 >= 0): return -abs(atan(p2/p1)) + pi
    elif (p1 < 0 and p2 < 0): return atan(p2/p1) + pi
    elif (p1 > 0 and p2 < 0): return -abs(atan(p2/p1)) + 2*pi
    elif (p1 == 0 and p2 < 0): return pi * 3/2
    elif (p1 == 0 and p2 == 0): return pi * 3/2

def RotMatrix3D(rotation=[0,0,0], is_radians=True, order='xyz'):
    roll, pitch, yaw = rotation[0], rotation[1], rotation[2]
    
    if not is_radians:
        roll = radians(roll)
        pitch = radians(pitch)
        yaw = radians(yaw)
    
    rotX = np.matrix([[1, 0, 0], [0, cos(roll), -sin(roll)], [0, sin(roll), cos(roll)]])
    rotY = np.matrix([[cos(pitch), 0, sin(pitch)], [0, 1, 0], [-sin(pitch), 0, cos(pitch)]])
    rotZ = np.matrix([[cos(yaw), -sin(yaw), 0], [sin(yaw), cos(yaw), 0], [0, 0, 1]])
    
    if order == 'xyz': rotationMatrix = rotZ * rotY * rotX
    elif order == 'xzy': rotationMatrix = rotY * rotZ * rotX
    elif order == 'yxz': rotationMatrix = rotZ * rotX * rotY
    elif order == 'yzx': rotationMatrix = rotX * rotZ * rotY
    elif order == 'zxy': rotationMatrix = rotY * rotX * rotZ
    elif order == 'zyx': rotationMatrix = rotX * rotY * rotZ
    
    return rotationMatrix

# ==================== KINEMATICS CLASS ====================

class Kinematics():
    
    def __init__(self):
        self.left_front = 0
        self.left_back = 1
        self.right_back = 2
        self.right_front = 3
        
        self.right_legs = [self.right_front, self.right_back]
        
        self.link_1 = 0.03
        self.link_2 = 0.115
        self.link_3 = 0.135
        self.phi = radians(90)
        
        self.length = 0.25
        self.width = 0.1085
        self.height = 0.0
        
        self.leg_origins = np.matrix([
            [self.length/2, self.width/2, 0],
            [-self.length/2, self.width/2, 0],
            [-self.length/2, -self.width/2, 0],
            [self.length/2, -self.width/2, 0],
            [self.length/2, self.width/2, 0]
        ])
    
    def leg_IK(self, xyz, rot=[0,0,0], legID=0, is_radians=True, center_offset=[0,0,0]):
        is_right = (legID in self.right_legs)
        XYZ = asarray((inv(RotMatrix3D(rot, is_radians)) * 
            ((array(xyz) + self.leg_origins[legID,:] - array(center_offset)).transpose())).transpose())
        xyz_ = asarray(XYZ - self.leg_origins[legID,:] + array(center_offset)).flatten()
        return self.leg_IK_calc(xyz_, is_right)

    def leg_IK_calc(self, xyz, is_right=False):
        x, y, z = xyz[0], xyz[1], xyz[2]
        len_A = norm([0, y, z])
        
        a_1 = point_to_rad(y, z)
        a_2 = asin(sin(self.phi) * self.link_1 / len_A)
        a_3 = pi - a_2 - self.phi
        
        if is_right:
            theta_1 = a_1 - a_3
        else:
            theta_1 = a_1 + a_3
            if theta_1 >= 2*pi: theta_1 -= 2*pi
        
        j2 = array([0, self.link_1*cos(theta_1), self.link_1*sin(theta_1)])
        j4 = array(xyz)
        j4_2_vec = j4 - j2
        
        if is_right:
            R = theta_1 - self.phi - pi/2
        else:
            R = theta_1 + self.phi - pi/2
        
        rot_mtx = RotMatrix3D([-R, 0, 0], is_radians=True)
        j4_2_vec_ = rot_mtx * (np.reshape(j4_2_vec, [3,1]))
        
        x_, y_, z_ = j4_2_vec_[0], j4_2_vec_[1], j4_2_vec_[2]
        len_B = norm([x_, z_])
        
        if len_B >= (self.link_2 + self.link_3):
            len_B = (self.link_2 + self.link_3) * 0.99999
        
        b_1 = point_to_rad(x_, z_)
        b_2 = acos((self.link_2**2 + len_B**2 - self.link_3**2) / (2 * self.link_2 * len_B))
        b_3 = acos((self.link_2**2 + self.link_3**2 - len_B**2) / (2 * self.link_2 * self.link_3))
        
        theta_2 = b_1 - b_2
        theta_3 = pi - b_3
        
        j1 = np.array([0, 0, 0])
        j3_ = np.reshape(np.array([self.link_2*cos(theta_2), 0, self.link_2*sin(theta_2)]), [3,1])
        j3 = np.asarray(j2 + np.reshape(np.linalg.inv(rot_mtx)*j3_, [1,3])).flatten()
        
        j4_ = j3_ + np.reshape(np.array([self.link_3*cos(theta_2+theta_3), 0, self.link_3*sin(theta_2+theta_3)]), [3,1])
        j4 = np.asarray(j2 + np.reshape(np.linalg.inv(rot_mtx)*j4_, [1,3])).flatten()
        
        angles = self.angle_corrector(angles=[theta_1, theta_2, theta_3], is_right=is_right)
        return [angles[0], angles[1], angles[2], j1, j2, j3, j4]
    
    def base_pose(self, rot=[0,0,0], is_radians=True, center_offset=[0,0,0]):
        offset = RotMatrix3D(rot, is_radians) * (matrix(center_offset).transpose()) - matrix(center_offset).transpose()
        rotated_base = RotMatrix3D(rot, is_radians) * self.leg_origins.transpose() - offset
        return rotated_base.transpose()
    
    def leg_pose(self, xyz, rot, legID, is_radians, center_offset=[0,0,0]):
        pose_relative = self.leg_IK(xyz, rot, legID, is_radians, center_offset)[3:]
        pose_true = RotMatrix3D(rot, is_radians) * (array(pose_relative).transpose())
        return pose_true.transpose()
    
    def angle_corrector(self, angles=[0,0,0], is_right=True):
        angles[1] -= 1.5*pi
        if is_right:
            theta_1 = angles[0] - pi
            theta_2 = angles[1] + 45*pi/180
        else:
            if angles[0] > pi: theta_1 = angles[0] - 2*pi
            else: theta_1 = angles[0]
            theta_2 = -angles[1] - 45*pi/180
        theta_3 = -angles[2] + 45*pi/180
        return [theta_1, theta_2, theta_3]

# ==================== GAIT GENERATOR ====================

class TrotGait:
    """Trot Gait Generator - 2 chân chéo nhau cùng bước"""
    
    def __init__(self, step_length=0.06, step_height=0.03, cycle_time=2.0, duty_factor=0.7):
        """
        Args:
            step_length: Độ dài bước (m) - từ trước ra sau
            step_height: Độ cao nhấc chân (m) trong swing phase
            cycle_time: Thời gian 1 chu kỳ (giây)
            duty_factor: Tỷ lệ stance phase (0.7 = 70% stance, 30% swing)
        """
        self.step_length = step_length
        self.step_height = step_height
        self.cycle_time = cycle_time
        self.duty_factor = duty_factor
        
        # Vị trí đứng cơ bản (standing pose từ ảnh của bạn)
        self.standing_pos = {
            0: [0.00, 0.03, -0.18],   # Left Front
            1: [0.00, 0.03, -0.18],   # Left Back
            2: [0.00, -0.03, -0.18],  # Right Back
            3: [0.00, -0.03, -0.18]   # Right Front
        }
        
        # Trot gait: LF+RB một nhóm, RF+LB một nhóm
        self.group1 = [0, 2]  # LF, RB
        self.group2 = [3, 1]  # RF, LB
    
    def get_foot_position(self, leg_id, t):
        """
        Tính vị trí chân tại thời điểm t
        
        Args:
            leg_id: ID của chân (0-3)
            t: Thời gian hiện tại (giây)
        
        Returns:
            [x, y, z]: Vị trí chân
        """
        # Lấy vị trí đứng cơ bản
        base_x, base_y, base_z = self.standing_pos[leg_id]
        
        # Tính phase (0 -> 1) trong chu kỳ
        phase = (t % self.cycle_time) / self.cycle_time
        
        # Xác định nhóm của chân
        # Group 1 bắt đầu ở phase 0, Group 2 bắt đầu ở phase 0.5
        if leg_id in self.group1:
            leg_phase = phase
        else:
            leg_phase = (phase + 0.5) % 1.0
        
        # Tính stance/swing
        if leg_phase < self.duty_factor:
            # STANCE PHASE: Chân chạm đất, di chuyển từ TRƯỚC ra SAU
            # Tỷ lệ trong stance phase (0 -> 1)
            stance_ratio = leg_phase / self.duty_factor
            
            # X: Từ +step_length/2 -> -step_length/2
            x = base_x + self.step_length/2 - stance_ratio * self.step_length
            y = base_y
            z = base_z  # Giữ nguyên độ cao
            
        else:
            # SWING PHASE: Chân nhấc lên, di chuyển từ SAU ra TRƯỚC
            swing_ratio = (leg_phase - self.duty_factor) / (1.0 - self.duty_factor)
            
            # X: Từ -step_length/2 -> +step_length/2
            x = base_x - self.step_length/2 + swing_ratio * self.step_length
            y = base_y
            
            # Z: Quỹ đạo parabol (nhấc lên giữa swing)
            # Đỉnh ở giữa swing phase
            z = base_z + self.step_height * (4 * swing_ratio * (1 - swing_ratio))
        
        return [x, y, z]
    
    def get_all_feet_positions(self, t):
        """Lấy vị trí tất cả 4 chân tại thời điểm t"""
        return [self.get_foot_position(i, t) for i in range(4)]

# ==================== ANIMATION ====================

class WalkingAnimation:
    def __init__(self):
        self.robot = Kinematics()
        self.gait = TrotGait(
            step_length=0.065,    # 8cm bước
            step_height=0.045,    # 5cm nhấc chân (motor yếu nên thấp)
            cycle_time=1.3,      # 1 giây/bước (chậm để motor không quá tải)
            duty_factor=0.60     # 60% stance, 40% swing
        )
        
        self.fig = plt.figure(figsize=(14, 8))
        self.fig.suptitle('Quadruped Walking Animation - Trot Gait', 
                         fontsize=16, fontweight='bold')
        
        self.ax = self.fig.add_subplot(111, projection='3d')
        self.time_text = self.fig.text(0.02, 0.95, '', fontsize=12, 
                                       bbox=dict(boxstyle='round', facecolor='lightblue'))
        self.phase_text = self.fig.text(0.02, 0.90, '', fontsize=10,
                                       bbox=dict(boxstyle='round', facecolor='lightgreen'))
        
        self.rot = [0, 0, 0]
        self.current_time = 0
        
    def init_plot(self):
        """Khởi tạo plot"""
        limit = 0.25
        self.ax.set_xlim(-limit, limit)
        self.ax.set_ylim(-limit, limit)
        self.ax.set_zlim(-limit, limit)
        self.ax.set_xlabel("X (m)", fontweight='bold')
        self.ax.set_ylabel("Y (m)", fontweight='bold')
        self.ax.set_zlabel("Z (m)", fontweight='bold')
        self.ax.grid(True, alpha=0.3)
        self.ax.view_init(elev=20, azim=45)
        return []
    
    def update_frame(self, frame):
        """Update mỗi frame"""
        self.ax.clear()
        
        dt = 0.05  
        self.current_time = frame * dt
        
        xyz = self.gait.get_all_feet_positions(self.current_time)
        
        # Setup plot
        limit = 0.25
        self.ax.set_xlim(-limit, limit)
        self.ax.set_ylim(-limit, limit)
        self.ax.set_zlim(-limit, limit)
        self.ax.set_xlabel("X (m)", fontweight='bold')
        self.ax.set_ylabel("Y (m)", fontweight='bold')
        self.ax.set_zlabel("Z (m)", fontweight='bold')
        # self.ax.set_title("Robot Walking", fontsize=12, fontweight='bold')
        
        # Plot base
        p = (self.robot.base_pose(self.rot, True, [0,0,0])).transpose()
        self.ax.plot3D(asarray(p[0,:]).flatten(), asarray(p[1,:]).flatten(), 
                      asarray(p[2,:]).flatten(), 'r-', linewidth=4, label='Body')
        
        # Plot legs
        colors = ['#3b82f6', '#8b5cf6', '#ec4899', '#10b981']
        leg_names = ['LF', 'LB', 'RB', 'RF']
        markers = ['o', 's', '^', 'D']
        
        for leg in range(4):
            try:
                p = ((self.robot.leg_pose(xyz[leg], self.rot, leg, True, [0,0,0]) 
                     + self.robot.base_pose(self.rot, True, [0,0,0])[leg]).transpose())
                
                phase = (self.current_time % self.gait.cycle_time) / self.gait.cycle_time
                if leg in self.gait.group1:
                    leg_phase = phase
                else:
                    leg_phase = (phase + 0.5) % 1.0
                
                # Stance = đậm, Swing = nhạt
                alpha = 1.0 if leg_phase < self.gait.duty_factor else 0.5
                linestyle = '-' if leg_phase < self.gait.duty_factor else '--'
                
                self.ax.plot3D(asarray(p[0,:]).flatten(), asarray(p[1,:]).flatten(), 
                              asarray(p[2,:]).flatten(), color=colors[leg], linewidth=3,
                              marker=markers[leg], markersize=6, label=leg_names[leg],
                              alpha=alpha, linestyle=linestyle)
            except:
                pass
        
        # Vẽ quỹ đạo chân (trail)
        trail_time = 0.5  # 0.5 giây
        if frame > 10:
            for leg in range(4):
                trail_points = []
                for past_frame in range(max(0, frame-10), frame):
                    past_time = past_frame * dt
                    past_xyz = self.gait.get_all_feet_positions(past_time)
                    trail_points.append(past_xyz[leg])
                
                if len(trail_points) > 1:
                    trail_points = np.array(trail_points)
                    self.ax.plot3D(trail_points[:,0], trail_points[:,1], trail_points[:,2],
                                  color=colors[leg], alpha=0.3, linewidth=1)
        
        self.ax.legend(loc='upper right', fontsize=9)
        self.ax.grid(True, alpha=0.3)
        
        # Update text
        self.time_text.set_text(f'⏱️ Time: {self.current_time:.2f}s | Cycle: {int(self.current_time/self.gait.cycle_time)+1}')
        
        phase = (self.current_time % self.gait.cycle_time) / self.gait.cycle_time
        group1_phase = "STANCE" if phase < self.gait.duty_factor else "SWING"
        group2_phase = "SWING" if phase < 0.5 else ("STANCE" if phase < (0.5 + self.gait.duty_factor) else "SWING")
        
        self.phase_text.set_text(f'🐾 LF+RB: {group1_phase} | RF+LB: {group2_phase}')
        
        return []
    
    def animate(self, frames=200):
        """Chạy animation"""
        anim = FuncAnimation(self.fig, self.update_frame, init_func=self.init_plot,
                           frames=frames, interval=50, blit=False, repeat=True)
        return anim

# ==================== MAIN ====================

def main():
    print("\n" + "="*70)
    print("🐕 QUADRUPED WALKING ANIMATION - TROT GAIT")
    print("="*70)
    print("\n📊 Gait Parameters:")
    print("  • Gait Type: Trot (LF+RB, RF+LB)")
    print("  • Step Length: 6cm")
    print("  • Step Height: 3cm (low for weak motors)")
    print("  • Cycle Time: 2.0s (slow and stable)")
    print("  • Duty Factor: 70% stance, 30% swing")
    print("\n🎬 Animation:")
    print("  • Solid line = Stance phase (chân chạm đất)")
    print("  • Dashed line = Swing phase (chân lơ lửng)")
    print("  • Trail shows foot trajectory")
    print("\n💡 Tip: Close window to stop animation")
    print("="*70 + "\n")
    
    animator = WalkingAnimation()
    anim = animator.animate(frames=400)
    
    plt.tight_layout()
    plt.show()
    
    print("\n👋 Animation stopped!\n")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n⚠️  Program interrupted by user")
    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback
        traceback.print_exc()