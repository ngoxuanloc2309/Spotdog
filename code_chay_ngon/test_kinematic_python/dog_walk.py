import numpy as np
from numpy.linalg import inv, norm
from numpy import array, asarray, matrix
from math import atan, pi, radians, cos, sin, asin, acos, degrees
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.widgets import Slider, Button, RadioButtons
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
        self.step_length = step_length
        self.step_height = step_height
        self.cycle_time = cycle_time
        self.duty_factor = duty_factor
        
        # Vị trí đứng cơ bản
        self.standing_pos = {
            0: [0.00, 0.05, -0.18],   # Left Front
            1: [0.00, 0.05, -0.18],   # Left Back
            2: [0.00, -0.05, -0.18],  # Right Back
            3: [0.00, -0.05, -0.18]   # Right Front
        }
        
        # Trot gait: LF+RB một nhóm, RF+LB một nhóm
        self.group1 = [0, 2]  # LF, RB
        self.group2 = [3, 1]  # RF, LB
    
    def get_foot_position(self, leg_id, t):
        """Tính vị trí chân tại thời điểm t"""
        base_x, base_y, base_z = self.standing_pos[leg_id]
        
        phase = (t % self.cycle_time) / self.cycle_time
        
        if leg_id in self.group1:
            leg_phase = phase
        else:
            leg_phase = (phase + 0.5) % 1.0
        
        if leg_phase < self.duty_factor:
            # STANCE PHASE
            stance_ratio = leg_phase / self.duty_factor
            x = base_x + self.step_length/2 - stance_ratio * self.step_length
            y = base_y
            z = base_z
        else:
            # SWING PHASE
            swing_ratio = (leg_phase - self.duty_factor) / (1.0 - self.duty_factor)
            x = base_x - self.step_length/2 + swing_ratio * self.step_length
            y = base_y
            z = base_z + self.step_height * (4 * swing_ratio * (1 - swing_ratio))
        
        return [x, y, z]
    
    def get_all_feet_positions(self, t):
        """Lấy vị trí tất cả 4 chân tại thời điểm t"""
        return [self.get_foot_position(i, t) for i in range(4)]

# ==================== INTERACTIVE GUI ====================

class RobotGUI:
    def __init__(self):
        self.robot = Kinematics()
        self.gait = TrotGait(step_length=0.06, step_height=0.03, 
                            cycle_time=2.0, duty_factor=0.70)
        
        # Initial positions
        self.xyz = [
            [0.00, 0.05, -0.18],
            [0.00, 0.05, -0.18],
            [0.00, -0.05, -0.18],
            [0.00, -0.05, -0.18]
        ]
        self.rot = [0, 0, 0]
        
        # Animation state
        self.is_walking = False
        self.animation = None
        self.walk_time = 0
        
        # Create figure
        self.fig = plt.figure(figsize=(18, 10))
        self.fig.suptitle('🐕 Interactive Quadruped Robot Controller', fontsize=16, fontweight='bold')
        
        # 3D plot
        self.ax = self.fig.add_subplot(121, projection='3d')
        
        # Sliders area
        self.setup_sliders()
        
        # Initial plot
        self.update_plot()
        
    def setup_sliders(self):
        """Create all control sliders"""
        
        # === ROTATION SLIDERS ===
        ax_roll = plt.axes([0.55, 0.90, 0.35, 0.02])
        ax_pitch = plt.axes([0.55, 0.86, 0.35, 0.02])
        ax_yaw = plt.axes([0.55, 0.82, 0.35, 0.02])
        
        self.slider_roll = Slider(ax_roll, 'Roll', -45, 45, valinit=0, valstep=1, color='#ef4444')
        self.slider_pitch = Slider(ax_pitch, 'Pitch', -45, 45, valinit=0, valstep=1, color='#f59e0b')
        self.slider_yaw = Slider(ax_yaw, 'Yaw', -45, 45, valinit=0, valstep=1, color='#10b981')
        
        # === LEG 0 (LEFT FRONT) ===
        base_y = 0.75
        ax_lf_x = plt.axes([0.55, base_y, 0.35, 0.015])
        ax_lf_y = plt.axes([0.55, base_y-0.025, 0.35, 0.015])
        ax_lf_z = plt.axes([0.55, base_y-0.050, 0.35, 0.015])
        
        self.slider_lf_x = Slider(ax_lf_x, 'LF X', -0.2, 0.2, valinit=0.00, valstep=0.01, color='#3b82f6')
        self.slider_lf_y = Slider(ax_lf_y, 'LF Y', -0.15, 0.15, valinit=0.05, valstep=0.01, color='#3b82f6')
        self.slider_lf_z = Slider(ax_lf_z, 'LF Z', -0.25, 0.0, valinit=-0.18, valstep=0.01, color='#3b82f6')
        
        # === LEG 1 (LEFT BACK) ===
        base_y = 0.62
        ax_lb_x = plt.axes([0.55, base_y, 0.35, 0.015])
        ax_lb_y = plt.axes([0.55, base_y-0.025, 0.35, 0.015])
        ax_lb_z = plt.axes([0.55, base_y-0.050, 0.35, 0.015])
        
        self.slider_lb_x = Slider(ax_lb_x, 'LB X', -0.2, 0.2, valinit=0.00, valstep=0.01, color='#8b5cf6')
        self.slider_lb_y = Slider(ax_lb_y, 'LB Y', -0.15, 0.15, valinit=0.05, valstep=0.01, color='#8b5cf6')
        self.slider_lb_z = Slider(ax_lb_z, 'LB Z', -0.25, 0.0, valinit=-0.18, valstep=0.01, color='#8b5cf6')
        
        # === LEG 2 (RIGHT BACK) ===
        base_y = 0.49
        ax_rb_x = plt.axes([0.55, base_y, 0.35, 0.015])
        ax_rb_y = plt.axes([0.55, base_y-0.025, 0.35, 0.015])
        ax_rb_z = plt.axes([0.55, base_y-0.050, 0.35, 0.015])
        
        self.slider_rb_x = Slider(ax_rb_x, 'RB X', -0.2, 0.2, valinit=0.00, valstep=0.01, color='#ec4899')
        self.slider_rb_y = Slider(ax_rb_y, 'RB Y', -0.15, 0.15, valinit=-0.05, valstep=0.01, color='#ec4899')
        self.slider_rb_z = Slider(ax_rb_z, 'RB Z', -0.25, 0.0, valinit=-0.18, valstep=0.01, color='#ec4899')
        
        # === LEG 3 (RIGHT FRONT) ===
        base_y = 0.36
        ax_rf_x = plt.axes([0.55, base_y, 0.35, 0.015])
        ax_rf_y = plt.axes([0.55, base_y-0.025, 0.35, 0.015])
        ax_rf_z = plt.axes([0.55, base_y-0.050, 0.35, 0.015])
        
        self.slider_rf_x = Slider(ax_rf_x, 'RF X', -0.2, 0.2, valinit=0.00, valstep=0.01, color='#10b981')
        self.slider_rf_y = Slider(ax_rf_y, 'RF Y', -0.15, 0.15, valinit=-0.05, valstep=0.01, color='#10b981')
        self.slider_rf_z = Slider(ax_rf_z, 'RF Z', -0.25, 0.0, valinit=-0.18, valstep=0.01, color='#10b981')
        
        # === BUTTONS ===
        ax_reset = plt.axes([0.55, 0.22, 0.15, 0.04])
        self.btn_reset = Button(ax_reset, 'Reset', color='#dc2626', hovercolor='#ef4444')
        self.btn_reset.on_clicked(self.reset)
        
        ax_stand = plt.axes([0.72, 0.22, 0.18, 0.04])
        self.btn_stand = Button(ax_stand, 'Standing Pose', color='#2563eb', hovercolor='#3b82f6')
        self.btn_stand.on_clicked(self.standing_pose)
        
        ax_walk = plt.axes([0.55, 0.17, 0.15, 0.04])
        self.btn_walk = Button(ax_walk, '▶️ Start Walking', color='#16a34a', hovercolor='#22c55e')
        self.btn_walk.on_clicked(self.toggle_walking)
        
        ax_sit = plt.axes([0.72, 0.17, 0.18, 0.04])
        self.btn_sit = Button(ax_sit, 'Sitting Pose', color='#9333ea', hovercolor='#a855f7')
        self.btn_sit.on_clicked(self.sitting_pose)
        
        # === INFO TEXT ===
        self.info_text = self.fig.text(0.2, 0.05, '', fontsize=9, family='monospace',
                                       bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.3))
        
        # Connect sliders to update function
        self.slider_roll.on_changed(self.update)
        self.slider_pitch.on_changed(self.update)
        self.slider_yaw.on_changed(self.update)
        
        self.slider_lf_x.on_changed(self.update)
        self.slider_lf_y.on_changed(self.update)
        self.slider_lf_z.on_changed(self.update)
        
        self.slider_lb_x.on_changed(self.update)
        self.slider_lb_y.on_changed(self.update)
        self.slider_lb_z.on_changed(self.update)
        
        self.slider_rb_x.on_changed(self.update)
        self.slider_rb_y.on_changed(self.update)
        self.slider_rb_z.on_changed(self.update)
        
        self.slider_rf_x.on_changed(self.update)
        self.slider_rf_y.on_changed(self.update)
        self.slider_rf_z.on_changed(self.update)
    
    def toggle_walking(self, event):
        """Bật/tắt chế độ đi bộ"""
        if not self.is_walking:
            # Bắt đầu đi
            self.is_walking = True
            self.walk_time = 0
            self.btn_walk.label.set_text('⏸️ Stop Walking')
            self.btn_walk.color = '#dc2626'
            self.btn_walk.hovercolor = '#ef4444'
            
            # Disable sliders
            self.disable_sliders()
            
            # Start animation
            self.animation = FuncAnimation(self.fig, self.animate_walk, 
                                          interval=50, blit=False)
            print("🐕 Walking started!")
        else:
            # Dừng đi
            self.stop_walking()
    
    def stop_walking(self):
        """Dừng animation đi bộ"""
        self.is_walking = False
        self.btn_walk.label.set_text('▶️ Start Walking')
        self.btn_walk.color = '#16a34a'
        self.btn_walk.hovercolor = '#22c55e'
        
        # Enable sliders
        self.enable_sliders()
        
        # Stop animation
        if self.animation:
            self.animation.event_source.stop()
            self.animation = None
        
        # Return to standing pose
        self.standing_pose(None)
        print("🛑 Walking stopped!")
    
    def disable_sliders(self):
        """Vô hiệu hóa sliders khi đang đi"""
        for slider in [self.slider_lf_x, self.slider_lf_y, self.slider_lf_z,
                      self.slider_lb_x, self.slider_lb_y, self.slider_lb_z,
                      self.slider_rb_x, self.slider_rb_y, self.slider_rb_z,
                      self.slider_rf_x, self.slider_rf_y, self.slider_rf_z]:
            slider.disconnect_events()
    
    def enable_sliders(self):
        """Kích hoạt lại sliders"""
        self.slider_lf_x.on_changed(self.update)
        self.slider_lf_y.on_changed(self.update)
        self.slider_lf_z.on_changed(self.update)
        self.slider_lb_x.on_changed(self.update)
        self.slider_lb_y.on_changed(self.update)
        self.slider_lb_z.on_changed(self.update)
        self.slider_rb_x.on_changed(self.update)
        self.slider_rb_y.on_changed(self.update)
        self.slider_rb_z.on_changed(self.update)
        self.slider_rf_x.on_changed(self.update)
        self.slider_rf_y.on_changed(self.update)
        self.slider_rf_z.on_changed(self.update)
    
    def animate_walk(self, frame):
        """Update animation mỗi frame"""
        if not self.is_walking:
            return
        
        dt = 0.05
        self.walk_time += dt
        
        # Lấy vị trí chân từ gait generator
        self.xyz = self.gait.get_all_feet_positions(self.walk_time)
        
        # Update sliders để reflect vị trí hiện tại
        self.slider_lf_x.set_val(self.xyz[0][0])
        self.slider_lf_y.set_val(self.xyz[0][1])
        self.slider_lf_z.set_val(self.xyz[0][2])
        
        self.slider_lb_x.set_val(self.xyz[1][0])
        self.slider_lb_y.set_val(self.xyz[1][1])
        self.slider_lb_z.set_val(self.xyz[1][2])
        
        self.slider_rb_x.set_val(self.xyz[2][0])
        self.slider_rb_y.set_val(self.xyz[2][1])
        self.slider_rb_z.set_val(self.xyz[2][2])
        
        self.slider_rf_x.set_val(self.xyz[3][0])
        self.slider_rf_y.set_val(self.xyz[3][1])
        self.slider_rf_z.set_val(self.xyz[3][2])
        
        # Update plot
        self.update_plot()
        self.update_info_walking()
    
    def update(self, val=None):
        """Update robot based on slider values"""
        if self.is_walking:
            return  # Không update khi đang đi
            
        self.rot = [
            radians(self.slider_roll.val),
            radians(self.slider_pitch.val),
            radians(self.slider_yaw.val)
        ]
        
        self.xyz = [
            [self.slider_lf_x.val, self.slider_lf_y.val, self.slider_lf_z.val],
            [self.slider_lb_x.val, self.slider_lb_y.val, self.slider_lb_z.val],
            [self.slider_rb_x.val, self.slider_rb_y.val, self.slider_rb_z.val],
            [self.slider_rf_x.val, self.slider_rf_y.val, self.slider_rf_z.val]
        ]
        
        self.update_plot()
        self.update_info()
    
    def update_plot(self):
        """Redraw the robot"""
        self.ax.clear()
        
        limit = 0.25
        self.ax.set_xlim(-limit, limit)
        self.ax.set_ylim(-limit, limit)
        self.ax.set_zlim(-limit, limit)
        self.ax.set_xlabel("X (m)", fontweight='bold')
        self.ax.set_ylabel("Y (m)", fontweight='bold')
        self.ax.set_zlabel("Z (m)", fontweight='bold')
        
        title = "🚶 WALKING MODE" if self.is_walking else "Robot 3D Visualization"
        self.ax.set_title(title, fontsize=12, fontweight='bold')
        
        # Plot base
        p = (self.robot.base_pose(self.rot, True, [0,0,0])).transpose()
        self.ax.plot3D(asarray(p[0,:]).flatten(), asarray(p[1,:]).flatten(), 
                      asarray(p[2,:]).flatten(), 'r-', linewidth=4, label='Body')
        
        # Plot legs
        colors = ['#3b82f6', '#8b5cf6', '#ec4899', '#10b981']
        leg_names = ['Left Front', 'Left Back', 'Right Back', 'Right Front']
        
        for leg in range(4):
            try:
                p = ((self.robot.leg_pose(self.xyz[leg], self.rot, leg, True, [0,0,0]) 
                     + self.robot.base_pose(self.rot, True, [0,0,0])[leg]).transpose())
                
                # Nếu đang walking, thay đổi style theo phase
                if self.is_walking:
                    phase = (self.walk_time % self.gait.cycle_time) / self.gait.cycle_time
                    if leg in self.gait.group1:
                        leg_phase = phase
                    else:
                        leg_phase = (phase + 0.5) % 1.0
                    
                    alpha = 1.0 if leg_phase < self.gait.duty_factor else 0.7
                    linestyle = '-' if leg_phase < self.gait.duty_factor else '--'
                    linewidth = 4 if leg_phase < self.gait.duty_factor else 2.5
                else:
                    alpha = 1.0
                    linestyle = '-'
                    linewidth = 3
                
                self.ax.plot3D(asarray(p[0,:]).flatten(), asarray(p[1,:]).flatten(), 
                              asarray(p[2,:]).flatten(), color=colors[leg], linewidth=linewidth,
                              marker='o', markersize=5, label=leg_names[leg],
                              alpha=alpha, linestyle=linestyle)
            except:
                pass
        
        self.ax.legend(loc='upper left', fontsize=8)
        self.ax.grid(True, alpha=0.3)
        self.ax.view_init(elev=20, azim=45)
        
        plt.draw()
    
    def update_info(self):
        """Update info text with joint angles"""
        info = "📊 JOINT ANGLES (degrees):\n"
        leg_names = ['LF', 'LB', 'RB', 'RF']
        
        for i, xyz in enumerate(self.xyz):
            try:
                result = self.robot.leg_IK(xyz, self.rot, i, True, [0,0,0])
                angles = result[:3]
                info += f"{leg_names[i]}: θ1={degrees(angles[0]):6.1f}° θ2={degrees(angles[1]):6.1f}° θ3={degrees(angles[2]):6.1f}°\n"
            except:
                info += f"{leg_names[i]}: ERROR\n"
        
        self.info_text.set_text(info)
    
    def update_info_walking(self):
        """Update info during walking"""
        phase = (self.walk_time % self.gait.cycle_time) / self.gait.cycle_time
        cycle_num = int(self.walk_time / self.gait.cycle_time) + 1
        
        # Xác định phase của mỗi nhóm
        group1_phase = phase
        group2_phase = (phase + 0.5) % 1.0
        
        group1_status = "STANCE ▬" if group1_phase < self.gait.duty_factor else "SWING ⌢"
        group2_status = "STANCE ▬" if group2_phase < self.gait.duty_factor else "SWING ⌢"
        
        info = f"🐾 WALKING MODE - Cycle #{cycle_num}\n"
        info += f"⏱️ Time: {self.walk_time:.2f}s | Phase: {phase*100:.1f}%\n"
        info += f"🔵 LF+RB: {group1_status} ({group1_phase*100:.0f}%)\n"
        info += f"🟢 RF+LB: {group2_status} ({group2_phase*100:.0f}%)\n"
        info += "\n📊 JOINT ANGLES:\n"
        
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for i, xyz in enumerate(self.xyz):
            try:
                result = self.robot.leg_IK(xyz, self.rot, i, True, [0,0,0])
                angles = result[:3]
                info += f"{leg_names[i]}: θ1={degrees(angles[0]):5.1f}° θ2={degrees(angles[1]):5.1f}° θ3={degrees(angles[2]):5.1f}°\n"
            except:
                info += f"{leg_names[i]}: ERROR\n"
        
        self.info_text.set_text(info)
    
    def reset(self, event):
        """Reset to default pose"""
        if self.is_walking:
            self.stop_walking()
        
        self.slider_roll.set_val(0)
        self.slider_pitch.set_val(0)
        self.slider_yaw.set_val(0)
        self.standing_pose(event)
    
    def standing_pose(self, event):
        """Set standing pose"""
        if self.is_walking:
            self.stop_walking()
        
        self.slider_lf_x.set_val(0.00)
        self.slider_lf_y.set_val(0.05)
        self.slider_lf_z.set_val(-0.18)
        
        self.slider_lb_x.set_val(0.00)
        self.slider_lb_y.set_val(0.05)
        self.slider_lb_z.set_val(-0.18)
        
        self.slider_rb_x.set_val(0.00)
        self.slider_rb_y.set_val(-0.05)
        self.slider_rb_z.set_val(-0.18)
        
        self.slider_rf_x.set_val(0.00)
        self.slider_rf_y.set_val(-0.05)
        self.slider_rf_z.set_val(-0.18)
    
    def walking_pose(self, event):
        """DEPRECATED - Use toggle_walking instead"""
        pass
    
    def sitting_pose(self, event):
        """Set sitting pose"""
        if self.is_walking:
            self.stop_walking()
        
        self.slider_lf_z.set_val(-0.10)
        self.slider_rf_z.set_val(-0.10)
        self.slider_lb_z.set_val(-0.20)
        self.slider_rb_z.set_val(-0.20)
    
    def show(self):
        """Display the GUI"""
        plt.show()

# ==================== MAIN ====================

def main():
    print("\n" + "="*70)
    print("🐕 INTERACTIVE QUADRUPED ROBOT CONTROLLER WITH WALKING")
    print("="*70)
    print("\n🎮 Controls:")
    print("  • Use sliders to adjust robot position and orientation")
    print("  • Roll/Pitch/Yaw: Rotate entire robot body")
    print("  • X/Y/Z sliders: Control each leg position")
    print("\n🚶 Walking Mode:")
    print("  • Click '▶️ Start Walking' to start Trot gait animation")
    print("  • Sliders are disabled during walking")
    print("  • Click '⏸️ Stop Walking' to stop and return to manual control")
    print("  • Watch the phase indicators: STANCE ▬ / SWING ⌢")
    print("\n⚙️ Gait Settings:")
    print("  • Gait Type: Trot (LF+RB, RF+LB)")
    print("  • Step Length: 6cm")
    print("  • Step Height: 3cm (optimized for weak motors)")
    print("  • Cycle Time: 2.0s (slow and stable)")
    print("  • Duty Factor: 70% stance, 30% swing")
    print("\n💡 Tips:")
    print("  • Start from Standing Pose before walking")
    print("  • Watch joint angles update in real-time")
    print("  • Solid line = Stance phase (leg on ground)")
    print("  • Dashed line = Swing phase (leg in air)")
    print("  • Close window to exit")
    print("="*70 + "\n")
    
    gui = RobotGUI()
    gui.show()
    
    print("\n👋 Thanks for using the robot controller!\n")

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n\n⚠️  Program interrupted by user")
    except Exception as e:
        print(f"\n❌ Error: {e}")
        import traceback
        traceback.print_exc()