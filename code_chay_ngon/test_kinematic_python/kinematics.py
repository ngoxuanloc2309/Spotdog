import numpy as np
from numpy.linalg import inv, norm
from numpy import array, asarray, matrix
from math import *
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d import Axes3D

class Kinematics():
    
    def __init__(self):
        # Leg IDs
        self.left_front = 0
        self.left_back = 1
        self.right_back = 2
        self.right_front = 3
        
        self.right_legs = [self.right_front, self.right_back]
        
        # Link lengths
        self.link_1 = 0.03
        self.link_2 = 0.1115
        self.link_3 = 0.135
        self.phi = radians(90)
        
        # Body dimensions
        self.length = 0.25205
        self.width = 0.105577
        self.height = 0.0
        
        # Leg origins (coordinates of joint 1 for each leg)
        self.leg_origins = np.matrix([
            [self.length/2, self.width/2, 0],      # Left Front
            [-self.length/2, self.width/2, 0],     # Left Back
            [-self.length/2, -self.width/2, 0],    # Right Back
            [self.length/2, -self.width/2, 0],     # Right Front
            [self.length/2, self.width/2, 0]       # Close the rectangle
        ])
    
    def leg_IK(self, xyz, rot=[0,0,0], legID=0, is_radians=True, center_offset=[0,0,0]):
        """Inverse kinematics with rotation and offset"""
        is_right = (legID in self.right_legs)
        
        # Add offset of each leg from the axis of rotation
        XYZ = asarray((inv(RotMatrix3D(rot, is_radians)) * 
            ((array(xyz) + self.leg_origins[legID,:] - array(center_offset)).transpose())).transpose())
        
        # Subtract the offset to get coordinates relative to leg origin
        xyz_ = asarray(XYZ - self.leg_origins[legID,:] + array(center_offset)).flatten()
        
        return self.leg_IK_calc(xyz_, is_right)

    def leg_IK_calc(self, xyz, is_right=False):
        """Core IK calculation"""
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
            print(f'Warning: target coordinate [{x:.3f}, {y:.3f}, {z:.3f}] too far away')
        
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
    
    def base_pose(self, rot=[0,0,0], is_radians=True, center_offset=[0,0,0]):
        """Calculate base pose with rotation"""
        offset = RotMatrix3D(rot, is_radians) * \
            (matrix(center_offset).transpose()) - matrix(center_offset).transpose()
        
        rotated_base = RotMatrix3D(rot, is_radians) * self.leg_origins.transpose() - offset
        return rotated_base.transpose()
    
    def leg_pose(self, xyz, rot, legID, is_radians, center_offset=[0,0,0]):
        """Get coordinates of leg joints relative to j1"""
        pose_relative = self.leg_IK(xyz, rot, legID, is_radians, center_offset)[3:]
        pose_true = RotMatrix3D(rot, is_radians) * (array(pose_relative).transpose())
        return pose_true.transpose()
    
    def angle_corrector(self, angles=[0,0,0], is_right=True):
        """Adjust angles for specific motor configurations"""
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
    
    def plot_base(self, ax, rot=[0,0,0], is_radians=True, center_offset=[0,0,0]):
        """Plot rectangular base"""
        p = (self.base_pose(rot, is_radians, center_offset)).transpose()
        ax.plot3D(asarray(p[0,:]).flatten(), 
                 asarray(p[1,:]).flatten(), 
                 asarray(p[2,:]).flatten(), 'r-', linewidth=3)
    
    def plot_leg(self, ax, xyz, rot=[0,0,0], legID=0, is_radians=True, center_offset=[0,0,0]):
        """Plot leg"""
        p = ((self.leg_pose(xyz, rot, legID, is_radians, center_offset) 
             + self.base_pose(rot, is_radians, center_offset)[legID]).transpose())
        ax.plot3D(asarray(p[0,:]).flatten(), 
                 asarray(p[1,:]).flatten(), 
                 asarray(p[2,:]).flatten(), 'b-', linewidth=2)
    
    def plot_robot(self, xyz, rot=[0,0,0], leg_N=4, is_radians=True, 
                   limit=0.250, center_offset=[0,0,0], title="Quadruped Robot"):
        """Plot complete robot"""
        fig = plt.figure(figsize=(12, 10))
        ax = fig.add_subplot(111, projection='3d')
        
        ax.set_xlim(-limit, limit)
        ax.set_ylim(-limit, limit)
        ax.set_zlim(-limit, limit)
        ax.set_xlabel("X (m)", fontsize=12)
        ax.set_ylabel("Y (m)", fontsize=12)
        ax.set_zlabel("Z (m)", fontsize=12)
        ax.set_title(title, fontsize=16, fontweight='bold')
        
        # Plot base
        self.plot_base(ax, rot, is_radians, center_offset)
        
        # Plot legs with different colors
        colors = ['blue', 'purple', 'magenta', 'green']
        leg_names = ['Left Front', 'Left Back', 'Right Back', 'Right Front']
        
        for leg in range(leg_N):
            p = ((self.leg_pose(xyz[leg], rot, leg, is_radians, center_offset) 
                 + self.base_pose(rot, is_radians, center_offset)[leg]).transpose())
            ax.plot3D(asarray(p[0,:]).flatten(), 
                     asarray(p[1,:]).flatten(), 
                     asarray(p[2,:]).flatten(), 
                     color=colors[leg], linewidth=2.5, label=leg_names[leg])
        
        ax.legend(loc='upper right')
        ax.grid(True, alpha=0.3)
        
        return fig