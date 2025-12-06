import numpy as np
from numpy.linalg import inv, norm
from numpy import array, asarray, matrix
from math import *
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D
from matplotlib.widgets import Slider, Button, RadioButtons
import matplotlib.patches as mpatches

def RotMatrix3D(rot, is_radians=True):
    """3D rotation matrix"""
    if not is_radians:
        rot = [radians(r) for r in rot]
    
    roll, pitch, yaw = rot[0], rot[1], rot[2]
    
    Rx = np.matrix([
        [1, 0, 0],
        [0, cos(roll), -sin(roll)],
        [0, sin(roll), cos(roll)]
    ])
    
    Ry = np.matrix([
        [cos(pitch), 0, sin(pitch)],
        [0, 1, 0],
        [-sin(pitch), 0, cos(pitch)]
    ])
    
    Rz = np.matrix([
        [cos(yaw), -sin(yaw), 0],
        [sin(yaw), cos(yaw), 0],
        [0, 0, 1]
    ])
    
    return Rz * Ry * Rx

def point_to_rad(x, y):
    """Convert point to angle"""
    x = float(x) if hasattr(x, '__iter__') else x
    y = float(y) if hasattr(y, '__iter__') else y
    return atan2(y, x)

class InteractiveQuadruped:
    
    def __init__(self):
        # Robot parameters
        self.link_1 = 0.03
        self.link_2 = 0.115
        self.link_3 = 0.135
        self.phi = radians(90)
        
        self.length = 0.25205
        self.width = 0.1085
        
        self.leg_origins = np.matrix([
            [self.length/2, self.width/2, 0],      # LF
            [-self.length/2, self.width/2, 0],     # LB
            [-self.length/2, -self.width/2, 0],    # RB
            [self.length/2, -self.width/2, 0],     # RF
            [self.length/2, self.width/2, 0]       # Close rectangle
        ])
        
        self.right_legs = [2, 3]  # RB, RF
        
        # Control mode
        self.control_mode = 'xyz'  # 'xyz' or 'joint'
        
        # Body orientation
        self.roll = 0
        self.pitch = 0
        self.yaw = 0
        
        # XYZ mode - foot positions
        self.foot_positions = {
            0: [0.1, 0.08, -0.15],   # LF
            1: [-0.1, 0.08, -0.15],  # LB
            2: [-0.1, -0.08, -0.15], # RB
            3: [0.1, -0.08, -0.15]   # RF
        }
        
        # Joint angle mode
        self.joint_angles = {
            0: [0, 0, 0],  # LF
            1: [0, 0, 0],  # LB
            2: [0, 0, 0],  # RB
            3: [0, 0, 0]   # RF
        }
        
        # Walking state
        self.is_walking = False
        self.walk_phase = 0
        
        # Initialize joint angles from default positions (will update after sliders created)
        for i in range(4):
            xyz = self.foot_positions[i]
            result = self.leg_IK(xyz, i)
            self.joint_angles[i] = [result[0], result[1], result[2]]
        
        self.setup_plot()
    
    def setup_plot(self):
        """Setup matplotlib figure and widgets"""
        self.fig = plt.figure(figsize=(16, 10))
        
        # Main 3D plot
        self.ax = self.fig.add_subplot(121, projection='3d')
        self.ax.set_xlim(-0.25, 0.25)
        self.ax.set_ylim(-0.25, 0.25)
        self.ax.set_zlim(-0.25, 0.25)
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.set_zlabel("Z (m)")
        self.ax.set_title("Quadruped Robot - Interactive Controller", fontweight='bold')
        
        # Walking status text (bottom left of 3D plot)
        self.walk_text = self.ax.text2D(0.02, 0.02, 'Status: Standing', 
                                        transform=self.ax.transAxes,
                                        fontsize=10, color='green',
                                        bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
        
        # Control panel area
        panel_left = 0.55
        slider_height = 0.015
        slider_spacing = 0.025
        
        # Mode selection
        mode_ax = plt.axes([panel_left, 0.92, 0.15, 0.06])
        self.mode_radio = RadioButtons(mode_ax, ('XYZ Mode', 'Joint Mode'))
        self.mode_radio.on_clicked(self.switch_mode)
        
        # Body orientation sliders
        y_pos = 0.85
        self.roll_slider = self.create_slider([panel_left, y_pos, 0.35, slider_height], 
                                              'Roll', -pi/4, pi/4, 0)
        y_pos -= slider_spacing
        self.pitch_slider = self.create_slider([panel_left, y_pos, 0.35, slider_height],
                                               'Pitch', -pi/4, pi/4, 0)
        y_pos -= slider_spacing
        self.yaw_slider = self.create_slider([panel_left, y_pos, 0.35, slider_height],
                                             'Yaw', -pi/4, pi/4, 0)
        
        # XYZ sliders (initially visible)
        y_pos -= slider_spacing * 1.5
        self.xyz_sliders = {}
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for i, leg_name in enumerate(leg_names):
            y_pos -= slider_spacing * 0.5
            plt.text(panel_left, y_pos + 0.01, leg_name, fontsize=10, fontweight='bold')
            y_pos -= slider_spacing
            
            self.xyz_sliders[f'{leg_name}_x'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} X', -0.2, 0.2, self.foot_positions[i][0])
            y_pos -= slider_spacing
            
            self.xyz_sliders[f'{leg_name}_y'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} Y', -0.15, 0.15, self.foot_positions[i][1])
            y_pos -= slider_spacing
            
            self.xyz_sliders[f'{leg_name}_z'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} Z', -0.25, 0.05, self.foot_positions[i][2])
        
        # Joint angle sliders (initially hidden)
        y_pos = 0.73
        self.joint_sliders = {}
        for i, leg_name in enumerate(leg_names):
            y_pos -= slider_spacing * 0.5
            self.joint_sliders[f'{leg_name}_label'] = plt.text(
                panel_left, y_pos + 0.01, leg_name, fontsize=10, 
                fontweight='bold', visible=False)
            y_pos -= slider_spacing
            
            self.joint_sliders[f'{leg_name}_j1'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} J1', -pi/2, pi/2, 0, visible=False)
            y_pos -= slider_spacing
            
            self.joint_sliders[f'{leg_name}_j2'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} J2', -pi, pi, 0, visible=False)
            y_pos -= slider_spacing
            
            self.joint_sliders[f'{leg_name}_j3'] = self.create_slider(
                [panel_left, y_pos, 0.35, slider_height],
                f'{leg_name} J3', -pi, pi, 0, visible=False)
        
        # Control buttons
        button_y = 0.05
        button_width = 0.1
        button_height = 0.04
        button_spacing = 0.11
        
        reset_ax = plt.axes([panel_left, button_y, button_width, button_height])
        self.reset_btn = Button(reset_ax, 'Reset')
        self.reset_btn.on_clicked(self.reset_pose)
        
        stand_ax = plt.axes([panel_left + button_spacing, button_y, button_width, button_height])
        self.stand_btn = Button(stand_ax, 'Standing')
        self.stand_btn.on_clicked(self.standing_pose)
        
        walk_ax = plt.axes([panel_left + 2*button_spacing, button_y, button_width, button_height])
        self.walk_btn = Button(walk_ax, 'Walk')
        self.walk_btn.on_clicked(self.toggle_walking)
        
        sit_ax = plt.axes([panel_left + 3*button_spacing, button_y, button_width, button_height])
        self.sit_btn = Button(sit_ax, 'Sit')
        self.sit_btn.on_clicked(self.sitting_pose)
        
        # Connect sliders to update function
        for slider in self.xyz_sliders.values():
            slider.on_changed(self.update_plot)
        for slider in self.joint_sliders.values():
            if isinstance(slider, Slider):
                slider.on_changed(self.update_plot)
        self.roll_slider.on_changed(self.update_plot)
        self.pitch_slider.on_changed(self.update_plot)
        self.yaw_slider.on_changed(self.update_plot)
        
        # Now initialize joint slider values
        self.sync_joint_sliders_from_angles()
        
        self.update_plot(None)
    
    def create_slider(self, pos, label, vmin, vmax, vinit, visible=True):
        """Create a slider"""
        ax = plt.axes(pos)
        ax.set_visible(visible)
        slider = Slider(ax, label, vmin, vmax, valinit=vinit)
        return slider
    
    def switch_mode(self, label):
        """Switch between XYZ and Joint control modes"""
        if label == 'XYZ Mode' and self.control_mode != 'xyz':
            # Switch to XYZ mode: update XYZ from current joint angles
            self.update_xyz_from_joints()
            self.control_mode = 'xyz'
            
            # Show XYZ sliders, hide joint sliders
            for slider in self.xyz_sliders.values():
                slider.ax.set_visible(True)
            for key, slider in self.joint_sliders.items():
                if isinstance(slider, Slider):
                    slider.ax.set_visible(False)
                else:  # text label
                    slider.set_visible(False)
            
        elif label == 'Joint Mode' and self.control_mode != 'joint':
            # Switch to Joint mode: update joints from current XYZ
            self.update_joints_from_xyz()
            self.control_mode = 'joint'
            
            # Hide XYZ sliders, show joint sliders
            for slider in self.xyz_sliders.values():
                slider.ax.set_visible(False)
            for key, slider in self.joint_sliders.items():
                if isinstance(slider, Slider):
                    slider.ax.set_visible(True)
                else:  # text label
                    slider.set_visible(True)
        
        plt.draw()
        self.update_plot(None)
    
    def leg_IK(self, xyz, legID):
        """Inverse kinematics"""
        is_right = (legID in self.right_legs)
        x, y, z = xyz[0], xyz[1], xyz[2]
        
        len_A = norm([0, y, z])
        
        a_1 = point_to_rad(y, z)
        a_2 = asin(sin(self.phi) * self.link_1 / len_A)
        a_3 = pi - a_2 - self.phi
        
        if is_right:
            theta_1 = a_1 - a_3
        else:
            theta_1 = a_1 + a_3
            if theta_1 >= 2*pi:
                theta_1 -= 2*pi
        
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
        
        # Calculate joint positions
        j1 = np.array([0, 0, 0])
        
        j3_ = np.reshape(np.array([self.link_2*cos(theta_2), 0, self.link_2*sin(theta_2)]), [3,1])
        j3 = np.asarray(j2 + np.reshape(np.linalg.inv(rot_mtx)*j3_, [1,3])).flatten()
        
        j4_ = j3_ + np.reshape(np.array([
            self.link_3*cos(theta_2+theta_3), 0, self.link_3*sin(theta_2+theta_3)
        ]), [3,1])
        j4 = np.asarray(j2 + np.reshape(np.linalg.inv(rot_mtx)*j4_, [1,3])).flatten()
        
        angles = self.angle_corrector(angles=[theta_1, theta_2, theta_3], is_right=is_right)
        
        return [angles[0], angles[1], angles[2], j1, j2, j3, j4]
    
    def leg_FK(self, joints, legID):
        """Forward kinematics"""
        is_right = (legID in self.right_legs)
        j1, j2, j3 = joints[0], joints[1], joints[2]
        
        # Reverse angle correction
        j2_orig = j2
        j3_orig = j3
        
        if is_right:
            theta_1 = j1 + pi
            theta_2 = j2_orig - 45*pi/180
        else:
            if j1 > pi:
                theta_1 = j1 + 2*pi
            else:
                theta_1 = j1
            theta_2 = -j2_orig - 45*pi/180
        
        theta_3 = -j3_orig + 45*pi/180
        theta_2 += 1.5*pi
        
        # Calculate joint positions
        j1_pos = np.array([0, 0, 0])
        j2_pos = np.array([0, self.link_1*cos(theta_1), self.link_1*sin(theta_1)])
        
        if is_right:
            R = theta_1 - self.phi - pi/2
        else:
            R = theta_1 + self.phi - pi/2
        
        rot_mtx = RotMatrix3D([-R, 0, 0], is_radians=True)
        
        j3_ = np.reshape(np.array([self.link_2*cos(theta_2), 0, self.link_2*sin(theta_2)]), [3,1])
        j3_pos = np.asarray(j2_pos + np.reshape(np.linalg.inv(rot_mtx)*j3_, [1,3])).flatten()
        
        j4_ = j3_ + np.reshape(np.array([
            self.link_3*cos(theta_2+theta_3), 0, self.link_3*sin(theta_2+theta_3)
        ]), [3,1])
        j4_pos = np.asarray(j2_pos + np.reshape(np.linalg.inv(rot_mtx)*j4_, [1,3])).flatten()
        
        return [j1_pos, j2_pos, j3_pos, j4_pos]
    
    def angle_corrector(self, angles, is_right):
        """Adjust angles for motor configurations"""
        angles[1] -= 1.5*pi
        
        if is_right:
            theta_1 = angles[0] - pi
            theta_2 = angles[1] + 45*pi/180
        else:
            if angles[0] > pi:
                theta_1 = angles[0] - 2*pi
            else:
                theta_1 = angles[0]
            theta_2 = -angles[1] - 45*pi/180
        
        theta_3 = -angles[2] + 45*pi/180
        return [theta_1, theta_2, theta_3]
    
    def update_joints_from_xyz(self):
        """Update joint angles from XYZ positions"""
        for leg_id in range(4):
            xyz = self.foot_positions[leg_id]
            result = self.leg_IK(xyz, leg_id)
            self.joint_angles[leg_id] = [result[0], result[1], result[2]]
        
        self.sync_joint_sliders_from_angles()
    
    def sync_joint_sliders_from_angles(self):
        """Sync joint slider values from joint_angles array"""
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for leg_id in range(4):
            self.joint_sliders[f'{leg_names[leg_id]}_j1'].set_val(self.joint_angles[leg_id][0])
            self.joint_sliders[f'{leg_names[leg_id]}_j2'].set_val(self.joint_angles[leg_id][1])
            self.joint_sliders[f'{leg_names[leg_id]}_j3'].set_val(self.joint_angles[leg_id][2])
    
    def update_xyz_from_joints(self):
        """Update XYZ positions from joint angles"""
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for leg_id in range(4):
            joints = self.joint_angles[leg_id]
            result = self.leg_FK(joints, leg_id)
            end_effector = result[3]
            self.foot_positions[leg_id] = [end_effector[0], end_effector[1], end_effector[2]]
            
            # Update XYZ sliders
            self.xyz_sliders[f'{leg_names[leg_id]}_x'].set_val(end_effector[0])
            self.xyz_sliders[f'{leg_names[leg_id]}_y'].set_val(end_effector[1])
            self.xyz_sliders[f'{leg_names[leg_id]}_z'].set_val(end_effector[2])
    
    def update_plot(self, val):
        """Update the 3D plot"""
        self.ax.cla()
        self.ax.set_xlim(-0.25, 0.25)
        self.ax.set_ylim(-0.25, 0.25)
        self.ax.set_zlim(-0.25, 0.25)
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.set_zlabel("Z (m)")
        self.ax.set_title("Quadruped Robot - Interactive Controller", fontweight='bold')
        
        # Get current values
        self.roll = self.roll_slider.val
        self.pitch = self.pitch_slider.val
        self.yaw = self.yaw_slider.val
        
        rot = [self.roll, self.pitch, self.yaw]
        
        # Update from sliders
        leg_names = ['LF', 'LB', 'RB', 'RF']
        if self.control_mode == 'xyz':
            for i, leg_name in enumerate(leg_names):
                self.foot_positions[i] = [
                    self.xyz_sliders[f'{leg_name}_x'].val,
                    self.xyz_sliders[f'{leg_name}_y'].val,
                    self.xyz_sliders[f'{leg_name}_z'].val
                ]
        else:  # joint mode
            for i, leg_name in enumerate(leg_names):
                self.joint_angles[i] = [
                    self.joint_sliders[f'{leg_name}_j1'].val,
                    self.joint_sliders[f'{leg_name}_j2'].val,
                    self.joint_sliders[f'{leg_name}_j3'].val
                ]
        
        # Plot base
        rot_mtx = RotMatrix3D(rot, is_radians=True)
        rotated_base = (rot_mtx * self.leg_origins.transpose()).transpose()
        p = rotated_base.transpose()
        self.ax.plot3D(asarray(p[0,:]).flatten(), 
                      asarray(p[1,:]).flatten(), 
                      asarray(p[2,:]).flatten(), 'r-', linewidth=3, label='Body')
        
        # Plot legs
        colors = ['blue', 'purple', 'magenta', 'green']
        for leg_id in range(4):
            if self.control_mode == 'xyz':
                xyz = self.foot_positions[leg_id]
                result = self.leg_IK(xyz, leg_id)
                joints_pos = [result[3], result[4], result[5], result[6]]
            else:
                joints = self.joint_angles[leg_id]
                joints_pos = self.leg_FK(joints, leg_id)
            
            # Transform to world frame
            leg_points = []
            for jp in joints_pos:
                point = rot_mtx * np.reshape(jp, [3,1]) + rotated_base[leg_id].transpose()
                leg_points.append(np.asarray(point).flatten())
            
            leg_array = np.array(leg_points).T
            self.ax.plot3D(leg_array[0], leg_array[1], leg_array[2], 
                          color=colors[leg_id], linewidth=2.5, label=leg_names[leg_id])
        
        self.ax.legend(loc='upper right')
        self.ax.grid(True, alpha=0.3)
        
        # Update walking status text
        status = 'Walking...' if self.is_walking else 'Standing'
        color = 'red' if self.is_walking else 'green'
        self.walk_text = self.ax.text2D(0.02, 0.02, f'Status: {status}', 
                                        transform=self.ax.transAxes,
                                        fontsize=10, color=color,
                                        bbox=dict(boxstyle='round', facecolor='wheat', alpha=0.5))
        
        plt.draw()
    
    def reset_pose(self, event):
        """Reset to default pose"""
        self.roll_slider.set_val(0)
        self.pitch_slider.set_val(0)
        self.yaw_slider.set_val(0)
        
        default_positions = {
            0: [0.1, 0.08, -0.15],
            1: [-0.1, 0.08, -0.15],
            2: [-0.1, -0.08, -0.15],
            3: [0.1, -0.08, -0.15]
        }
        
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for i, leg_name in enumerate(leg_names):
            self.foot_positions[i] = default_positions[i]
            if self.control_mode == 'xyz':
                self.xyz_sliders[f'{leg_name}_x'].set_val(default_positions[i][0])
                self.xyz_sliders[f'{leg_name}_y'].set_val(default_positions[i][1])
                self.xyz_sliders[f'{leg_name}_z'].set_val(default_positions[i][2])
        
        if self.control_mode == 'joint':
            self.update_joints_from_xyz()
        
        self.is_walking = False
        self.update_plot(None)
    
    def standing_pose(self, event):
        """Set standing pose"""
        self.is_walking = False
        self.reset_pose(event)
    
    def sitting_pose(self, event):
        """Set sitting pose"""
        self.is_walking = False
        
        sitting_positions = {
            0: [0.15, 0.08, -0.1],   # LF - forward
            1: [-0.05, 0.08, -0.05], # LB - up
            2: [-0.05, -0.08, -0.05],# RB - up
            3: [0.15, -0.08, -0.1]   # RF - forward
        }
        
        leg_names = ['LF', 'LB', 'RB', 'RF']
        for i, leg_name in enumerate(leg_names):
            self.foot_positions[i] = sitting_positions[i]
            if self.control_mode == 'xyz':
                self.xyz_sliders[f'{leg_name}_x'].set_val(sitting_positions[i][0])
                self.xyz_sliders[f'{leg_name}_y'].set_val(sitting_positions[i][1])
                self.xyz_sliders[f'{leg_name}_z'].set_val(sitting_positions[i][2])
        
        if self.control_mode == 'joint':
            self.update_joints_from_xyz()
        
        self.update_plot(None)
    
    def toggle_walking(self, event):
        """Toggle walking animation"""
        self.is_walking = not self.is_walking
        if self.is_walking:
            self.walk_phase = 0
            self.animate_walking()
        self.update_plot(None)
    
    def animate_walking(self):
        """Animate walking gait"""
        if not self.is_walking:
            return
        
        stride_length = 0.06
        lift_height = 0.04
        
        # Trot gait phases
        phases = [
            self.walk_phase,                            # LF
            (self.walk_phase + pi) % (2*pi),           # LB
            self.walk_phase,                            # RB
            (self.walk_phase + pi) % (2*pi)            # RF
        ]
        
        base_x = [0.1, -0.1, -0.1, 0.1]
        base_y = [0.08, 0.08, -0.08, -0.08]
        
        for i in range(4):
            phase = phases[i]
            swing = phase < pi
            t = phase / pi if swing else (phase - pi) / pi
            
            x = -stride_length/2 + stride_length * t if swing else stride_length/2 - stride_length * t
            z = -0.15 + lift_height * sin(t * pi) if swing else -0.15
            
            self.foot_positions[i] = [base_x[i] + x, base_y[i], z]
        
        if self.control_mode == 'xyz':
            leg_names = ['LF', 'LB', 'RB', 'RF']
            for i, leg_name in enumerate(leg_names):
                self.xyz_sliders[f'{leg_name}_x'].set_val(self.foot_positions[i][0])
                self.xyz_sliders[f'{leg_name}_z'].set_val(self.foot_positions[i][2])
        elif self.control_mode == 'joint':
            self.update_joints_from_xyz()
        
        self.walk_phase = (self.walk_phase + 0.1) % (2*pi)
        
        self.update_plot(None)
        
        if self.is_walking:
            self.fig.canvas.mpl_connect('draw_event', 
                lambda event: self.fig.canvas.start_event_loop(0.05))
            self.animate_walking()
    
    def show(self):
        """Show the interactive plot"""
        plt.show()

# Create and show controller
if __name__ == '__main__':
    controller = InteractiveQuadruped()
    controller.show()