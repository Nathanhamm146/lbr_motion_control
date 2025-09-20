#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import matplotlib
matplotlib.use('TkAgg')  # Set backend before importing pyplot
import matplotlib.pyplot as plt
from std_msgs.msg import Float64MultiArray
import numpy as np
from collections import deque
import time

class TrajectoryVisualizer(Node):
    def __init__(self):
        super().__init__('trajectory_visualizer')
        
        # Data storage 
        self.max_points = 500
        self.time_data = deque(maxlen=self.max_points)
        self.joint_positions = [deque(maxlen=self.max_points) for _ in range(7)]
        self.joint_velocities = [deque(maxlen=self.max_points) for _ in range(7)]
        self.joint_accelerations = [deque(maxlen=self.max_points) for _ in range(7)]
        
        self.start_time = time.time()
        
        # Debug counters
        self.pos_count = 0
        self.vel_count = 0
        self.acc_count = 0
        
        # Subscribers
        self.pos_sub = self.create_subscription(
            Float64MultiArray, '/trajectory/positions', self.pos_callback, 10)
        self.vel_sub = self.create_subscription(
            Float64MultiArray, '/trajectory/velocities', self.vel_callback, 10)
        self.acc_sub = self.create_subscription(
            Float64MultiArray, '/trajectory/accelerations', self.acc_callback, 10)
        
        # Setup plots 
        self.setup_plots()
        
        # Timer for updating plots 
        self.plot_timer = self.create_timer(0.2, self.update_plots)  
        
        # Debug timer
        self.debug_timer = self.create_timer(2.0, self.debug_callback)
        
        self.get_logger().info("Trajectory Visualizer started!")
        
    def debug_callback(self):
        """Debug timer to report data reception status"""
        self.get_logger().info(f" Data: Pos={self.pos_count}, Vel={self.vel_count}, Acc={self.acc_count}")
        
    def setup_plots(self):
        plt.ion()  # Interactive mode
        self.fig, ((self.ax_pos, self.ax_vel), (self.ax_acc, self.ax_smooth)) = plt.subplots(2, 2, figsize=(14, 10))
        
        # Configure subplots
        self.ax_pos.set_title(' Joint Positions (rad)', fontweight='bold')
        self.ax_pos.set_xlabel('Time (s)')
        self.ax_pos.grid(True, alpha=0.3)
        
        self.ax_vel.set_title(' Joint Velocities (rad/s) - Reflexxes Output', fontweight='bold')
        self.ax_vel.set_xlabel('Time (s)')
        self.ax_vel.grid(True, alpha=0.3)
        
        self.ax_acc.set_title(' Joint Accelerations (rad/s²)', fontweight='bold')
        self.ax_acc.set_xlabel('Time (s)')
        self.ax_acc.grid(True, alpha=0.3)
        
        self.ax_smooth.set_title(' Reflexxes Smoothness Analysis', fontweight='bold')
        self.ax_smooth.set_xlabel('Time (s)')
        self.ax_smooth.set_ylabel('Total Joint Speed (rad/s)')
        self.ax_smooth.grid(True, alpha=0.3)
        
        plt.tight_layout()
        plt.show(block=False)
        
        print(" Matplotlib window created")
        
    def pos_callback(self, msg):
        self.pos_count += 1
        current_time = time.time() - self.start_time
        self.time_data.append(current_time)
        
        for i, pos in enumerate(msg.data):
            if i < 7:
                self.joint_positions[i].append(pos)
                
        if self.pos_count % 50 == 1:  # Log every 50th message
            self.get_logger().info(f" Position #{self.pos_count}: {len(msg.data)} joints")
                    
    def vel_callback(self, msg):
        self.vel_count += 1
        for i, vel in enumerate(msg.data):
            if i < 7:
                self.joint_velocities[i].append(vel)
                
        if self.vel_count % 50 == 1:  # Log every 50th message
            max_vel = max(abs(v) for v in msg.data) if msg.data else 0
            self.get_logger().info(f" Velocity #{self.vel_count}: max_vel = {max_vel:.3f}")
                    
    def acc_callback(self, msg):
        self.acc_count += 1
        for i, acc in enumerate(msg.data):
            if i < 7:
                self.joint_accelerations[i].append(acc)
                
        if self.acc_count % 50 == 1:  # Log every 50th message  
            max_acc = max(abs(a) for a in msg.data) if msg.data else 0
            self.get_logger().info(f" Acceleration #{self.acc_count}: max_acc = {max_acc:.3f}")
        
    def update_plots(self):
        """Update plots in main thread (called by ROS timer)"""
        try:
            if len(self.time_data) < 2:
                return
                
            # Clear all axes
            self.ax_pos.clear()
            self.ax_vel.clear()
            self.ax_acc.clear()
            self.ax_smooth.clear()
            
            # Re-setup grid and labels with better styling
            self.ax_pos.set_title(f' Joint Positions ({self.pos_count} updates)', fontweight='bold')
            self.ax_pos.set_xlabel('Time (s)')
            self.ax_pos.grid(True, alpha=0.3)
            
            self.ax_vel.set_title(f' Joint Velocities ({self.vel_count} updates)', fontweight='bold')
            self.ax_vel.set_xlabel('Time (s)')
            self.ax_vel.grid(True, alpha=0.3)
            
            self.ax_acc.set_title(f' Joint Accelerations ({self.acc_count} updates)', fontweight='bold')
            self.ax_acc.set_xlabel('Time (s)')
            self.ax_acc.grid(True, alpha=0.3)
            
            self.ax_smooth.set_title(' Total Joint Speed', fontweight='bold')
            self.ax_smooth.set_xlabel('Time (s)')
            self.ax_smooth.set_ylabel('Speed (rad/s)')
            self.ax_smooth.grid(True, alpha=0.3)
            
            time_array = np.array(self.time_data)
            colors = ['#FF6B6B', '#4ECDC4', '#45B7D1', '#96CEB4', '#FFEAA7', '#DDA0DD', '#98D8C8']
            
            # Plot joint positions
            for i in range(7):
                if len(self.joint_positions[i]) > 0:
                    self.ax_pos.plot(time_array[-len(self.joint_positions[i]):], 
                                   self.joint_positions[i], 
                                   color=colors[i], label=f'J{i+1}', linewidth=2, alpha=0.8)
            self.ax_pos.legend(fontsize=9)
            
            # Plot joint velocities 
            for i in range(7):
                if len(self.joint_velocities[i]) > 0:
                    self.ax_vel.plot(time_array[-len(self.joint_velocities[i]):], 
                                   self.joint_velocities[i], 
                                   color=colors[i], label=f'J{i+1}', linewidth=2.5, alpha=0.9)
            # Add velocity limit lines
            if len(time_array) > 0:
                self.ax_vel.axhline(y=0.5, color='red', linestyle='--', linewidth=2, alpha=0.7, label='±0.5 Limit')
                self.ax_vel.axhline(y=-0.5, color='red', linestyle='--', linewidth=2, alpha=0.7)
            self.ax_vel.legend(fontsize=9)
            
            # Plot joint accelerations
            for i in range(7):
                if len(self.joint_accelerations[i]) > 0:
                    self.ax_acc.plot(time_array[-len(self.joint_accelerations[i]):], 
                                   self.joint_accelerations[i], 
                                   color=colors[i], label=f'J{i+1}', linewidth=2, alpha=0.8)
            # Add acceleration limit lines
            if len(time_array) > 0:
                self.ax_acc.axhline(y=1.0, color='red', linestyle='--', linewidth=2, alpha=0.7, label='±1.0 Limit')
                self.ax_acc.axhline(y=-1.0, color='red', linestyle='--', linewidth=2, alpha=0.7)
            self.ax_acc.legend(fontsize=9)
            
            # Smoothness analysis - total joint speed
            if len(self.joint_velocities[0]) > 1:
                total_speed = []
                for j in range(len(self.joint_velocities[0])):
                    speed = sum(abs(self.joint_velocities[i][j]) for i in range(7) 
                               if j < len(self.joint_velocities[i]))
                    total_speed.append(speed)
                
                if len(total_speed) > 0:
                    self.ax_smooth.plot(time_array[-len(total_speed):], total_speed, 
                                      color='darkgreen', linewidth=4, alpha=0.8)
                    self.ax_smooth.fill_between(time_array[-len(total_speed):], total_speed, 
                                              alpha=0.3, color='lightgreen')
                    
                    if len(total_speed) > 10:
                        recent_data = total_speed[-50:] if len(total_speed) > 50 else total_speed
                        speed_variation = np.std(recent_data)
                        max_speed = max(recent_data)
                        avg_speed = np.mean(recent_data)
                        
                        smoothness_text = f'Variation: {speed_variation:.4f}\nMax: {max_speed:.3f}\nAvg: {avg_speed:.3f}'
                        self.ax_smooth.text(0.02, 0.98, smoothness_text, transform=self.ax_smooth.transAxes,
                                          fontsize=10, verticalalignment='top',
                                          bbox=dict(boxstyle='round', facecolor='lightblue', alpha=0.8))
                
            plt.tight_layout()
            plt.draw()
            
        except Exception as e:
            self.get_logger().error(f"Plotting error: {e}")

def main():
    rclpy.init()
    
    try:
        visualizer = TrajectoryVisualizer()
        
        print(" Trajectory Visualizer initialized successfully!")
        print(" Click points in RViz to see trajectory data")
        
        # Force window to appear and come to front
        try:
            manager = visualizer.fig.canvas.manager
            manager.window.wm_deiconify()
            manager.window.lift_()
            manager.window.focus_force()
            manager.window.attributes('-topmost', True)
            plt.pause(0.1)
            manager.window.attributes('-topmost', False)
            print(" Window brought to front")
        except Exception as e:
            print(f"  Window management: {e}")
        
        # NON-BLOCKING ROS spinning that allows matplotlib to work
        while rclpy.ok():
            # Spin ROS for a short time
            rclpy.spin_once(visualizer, timeout_sec=0.05)
            
            plt.pause(0.01)
            
            # bring window to front if it gets hidden
            if visualizer.pos_count > 0 and visualizer.pos_count % 500 == 0:
                try:
                    visualizer.fig.canvas.manager.window.lift_()
                except:
                    pass
        
    except KeyboardInterrupt:
        print("\n Shutting down trajectory visualizer...")
    finally:
        if 'visualizer' in locals():
            visualizer.destroy_node()
        rclpy.shutdown()
        
        print(" Keeping plot window open for analysis...")
        try:
            plt.show(block=True)  # Keep window open after ROS shuts down
        except:
            pass

if __name__ == '__main__':
    main()