"""
Sport Car Traction Control Simulator
=====================================
Interactive CPS demonstration with user-controlled throttle and brake.

Controls:
  [W] or [↑]  : Accelerate (throttle)
  [S] or [↓]  : Brake
  [SPACE]     : Full throttle (hold)
  [T]         : Toggle Traction Control ON/OFF
  [R]         : Reset (stop car)
  [1/2/3]     : Road condition (Dry/Wet/Ice)
  [ESC]       : Quit
"""
import sys
import os
sys.path.insert(0, os.path.abspath(os.path.dirname(__file__)))

import pygame
import math
import matplotlib
matplotlib.use('TkAgg')  # Use TkAgg backend for separate window
import matplotlib.pyplot as plt
from collections import deque
import numpy as np

from src.plant import VehiclePlant
from src.controller import TractionController
from src.sensors import Sensors


# ============================================================================
# SESSION RECORDER - Track performance data for TC ON vs OFF comparison
# ============================================================================
class SessionRecorder:
    """Records session data for post-session analysis"""
    
    def __init__(self):
        self.reset()
    
    def reset(self):
        """Clear all recorded data"""
        # TC ON data
        self.tc_on_times = []
        self.tc_on_speeds = []
        self.tc_on_slips = []
        self.tc_on_0_100_time = None
        self.tc_on_100_200_time = None
        self.tc_on_start_time = None
        self.tc_on_crossed_100 = False
        
        # TC OFF data
        self.tc_off_times = []
        self.tc_off_speeds = []
        self.tc_off_slips = []
        self.tc_off_0_100_time = None
        self.tc_off_100_200_time = None
        self.tc_off_start_time = None
        self.tc_off_crossed_100 = False
        
        # Current recording state
        self.last_tc_state = None
        self.recording_start_time = None
        self.has_data = False
    
    def record(self, time, speed_kmh, slip_ratio, tc_enabled, throttle):
        """Record a data point"""
        # Only record when throttle is applied (active driving)
        if throttle < 0.1:
            return
        
        # Only record slip once vehicle is moving to filter startup noise
        if speed_kmh < 5:
            return
        
        # Clamp slip to realistic range [0, 1] = [0%, 100%]
        slip_clamped = max(0.0, min(abs(slip_ratio), 1.0))
        
        self.has_data = True
        
        if tc_enabled:
            self._record_tc_on(time, speed_kmh, slip_clamped)
        else:
            self._record_tc_off(time, speed_kmh, slip_clamped)
    
    def _record_tc_on(self, time, speed_kmh, slip_clamped):
        """Record TC ON data"""
        # Start new recording if switching from OFF or first time
        if self.tc_on_start_time is None or (self.last_tc_state == False and speed_kmh < 5):
            self.tc_on_start_time = time
            self.tc_on_crossed_100 = False
        
        relative_time = time - self.tc_on_start_time
        self.tc_on_times.append(relative_time)
        self.tc_on_speeds.append(speed_kmh)
        self.tc_on_slips.append(slip_clamped * 100)  # Convert to percentage
        
        # Track 0-100 time
        if not self.tc_on_crossed_100 and speed_kmh >= 100:
            self.tc_on_0_100_time = relative_time
            self.tc_on_crossed_100 = True
        
        # Track 100-200 time
        if self.tc_on_crossed_100 and speed_kmh >= 200 and self.tc_on_100_200_time is None:
            self.tc_on_100_200_time = relative_time - (self.tc_on_0_100_time or 0)
        
        self.last_tc_state = True
    
    def _record_tc_off(self, time, speed_kmh, slip_clamped):
        """Record TC OFF data"""
        # Start new recording if switching from ON or first time
        if self.tc_off_start_time is None or (self.last_tc_state == True and speed_kmh < 5):
            self.tc_off_start_time = time
            self.tc_off_crossed_100 = False
        
        relative_time = time - self.tc_off_start_time
        self.tc_off_times.append(relative_time)
        self.tc_off_speeds.append(speed_kmh)
        self.tc_off_slips.append(slip_clamped * 100)  # Convert to percentage
        
        # Track 0-100 time
        if not self.tc_off_crossed_100 and speed_kmh >= 100:
            self.tc_off_0_100_time = relative_time
            self.tc_off_crossed_100 = True
        
        # Track 100-200 time
        if self.tc_off_crossed_100 and speed_kmh >= 200 and self.tc_off_100_200_time is None:
            self.tc_off_100_200_time = relative_time - (self.tc_off_0_100_time or 0)
        
        self.last_tc_state = False


# ============================================================================
# SESSION OVERVIEW - Display comparison plots after session ends
# ============================================================================
class SessionOverview:
    """Shows comparison plots after a session"""
    
    @staticmethod
    def show(recorder):
        """Display session overview with comparison plots"""
        if not recorder.has_data:
            print("\n[!] No driving data recorded. Drive with throttle to record data.")
            return
        
        has_tc_on = len(recorder.tc_on_times) > 10
        has_tc_off = len(recorder.tc_off_times) > 10
        
        if not has_tc_on and not has_tc_off:
            print("\n[!] Not enough data to display. Try a longer session.")
            return
        
        # Create figure with 2x2 subplots
        fig, axes = plt.subplots(2, 2, figsize=(14, 10))
        fig.canvas.manager.set_window_title('Session Overview - TC Comparison')
        fig.patch.set_facecolor('#1a1f2e')
        fig.suptitle('SESSION OVERVIEW: Traction Control Comparison', 
                     fontsize=16, fontweight='bold', color='#e2e8f0', y=0.98)
        
        # Style all axes
        for ax in axes.flat:
            ax.set_facecolor('#242938')
            ax.tick_params(colors='#a0aec0')
            ax.xaxis.label.set_color('#a0aec0')
            ax.yaxis.label.set_color('#a0aec0')
            ax.title.set_color('#e2e8f0')
            for spine in ax.spines.values():
                spine.set_color('#4a5568')
            ax.grid(True, alpha=0.3, color='#4a5568')
        
        # ===== PLOT 1: Speed Over Time =====
        ax1 = axes[0, 0]
        ax1.set_title('Speed Over Time', fontsize=14, fontweight='bold')
        ax1.set_xlabel('Time (s)')
        ax1.set_ylabel('Speed (km/h)')
        
        if has_tc_on:
            ax1.plot(recorder.tc_on_times, recorder.tc_on_speeds, 
                    color='#48bb78', linewidth=2, label='TC ON', alpha=0.9)
        if has_tc_off:
            ax1.plot(recorder.tc_off_times, recorder.tc_off_speeds, 
                    color='#f56565', linewidth=2, label='TC OFF', alpha=0.9)
        
        ax1.axhline(y=100, color='#4299e1', linestyle='--', alpha=0.5, label='100 km/h')
        ax1.axhline(y=200, color='#ed8936', linestyle='--', alpha=0.5, label='200 km/h')
        ax1.legend(loc='lower right', facecolor='#2d3748', edgecolor='#4a5568', labelcolor='#e2e8f0')
        ax1.set_ylim(0, 220)
        
        # ===== PLOT 2: Slip Ratio Comparison =====
        ax2 = axes[0, 1]
        ax2.set_title('Wheel Slip Over Time', fontsize=14, fontweight='bold')
        ax2.set_xlabel('Time (s)')
        ax2.set_ylabel('Slip Ratio (%)')
        
        if has_tc_on:
            ax2.plot(recorder.tc_on_times, recorder.tc_on_slips, 
                    color='#48bb78', linewidth=2, label='TC ON', alpha=0.9)
        if has_tc_off:
            ax2.plot(recorder.tc_off_times, recorder.tc_off_slips, 
                    color='#f56565', linewidth=2, label='TC OFF', alpha=0.9)
        
        ax2.axhline(y=12, color='#ecc94b', linestyle='--', alpha=0.5, label='Optimal slip (12%)')
        ax2.legend(loc='upper right', facecolor='#2d3748', edgecolor='#4a5568', labelcolor='#e2e8f0')
        ax2.set_ylim(0, 50)
        
        # ===== PLOT 3: 0-100 and 100-200 Bar Chart =====
        ax3 = axes[1, 0]
        ax3.set_title('Acceleration Times', fontsize=14, fontweight='bold')
        
        categories = ['0-100 km/h', '100-200 km/h']
        x = np.arange(len(categories))
        width = 0.35
        
        tc_on_times_data = [
            recorder.tc_on_0_100_time if recorder.tc_on_0_100_time else 0,
            recorder.tc_on_100_200_time if recorder.tc_on_100_200_time else 0
        ]
        tc_off_times_data = [
            recorder.tc_off_0_100_time if recorder.tc_off_0_100_time else 0,
            recorder.tc_off_100_200_time if recorder.tc_off_100_200_time else 0
        ]
        
        bars1 = ax3.bar(x - width/2, tc_on_times_data, width, label='TC ON', color='#48bb78', alpha=0.9)
        bars2 = ax3.bar(x + width/2, tc_off_times_data, width, label='TC OFF', color='#f56565', alpha=0.9)
        
        ax3.set_ylabel('Time (seconds)')
        ax3.set_xticks(x)
        ax3.set_xticklabels(categories)
        ax3.legend(loc='upper right', facecolor='#2d3748', edgecolor='#4a5568', labelcolor='#e2e8f0')
        
        # Add value labels on bars
        def add_labels(bars):
            for bar in bars:
                height = bar.get_height()
                if height > 0:
                    ax3.annotate(f'{height:.2f}s',
                                xy=(bar.get_x() + bar.get_width() / 2, height),
                                xytext=(0, 3), textcoords="offset points",
                                ha='center', va='bottom', color='#e2e8f0', fontsize=11)
                else:
                    ax3.annotate('N/A',
                                xy=(bar.get_x() + bar.get_width() / 2, 0.1),
                                xytext=(0, 3), textcoords="offset points",
                                ha='center', va='bottom', color='#718096', fontsize=10)
        
        add_labels(bars1)
        add_labels(bars2)
        
        # ===== PLOT 4: Summary Stats =====
        ax4 = axes[1, 1]
        ax4.set_title('Session Summary', fontsize=14, fontweight='bold')
        ax4.axis('off')
        
        # Create summary text
        summary_lines = []
        summary_lines.append("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
        summary_lines.append("")
        
        if has_tc_on:
            summary_lines.append("  TRACTION CONTROL ON:")
            summary_lines.append(f"    • Max speed: {max(recorder.tc_on_speeds):.1f} km/h")
            summary_lines.append(f"    • Avg slip: {np.mean(recorder.tc_on_slips):.1f}%")
            summary_lines.append(f"    • Max slip: {max(recorder.tc_on_slips):.1f}%")
            if recorder.tc_on_0_100_time:
                summary_lines.append(f"    • 0-100 km/h: {recorder.tc_on_0_100_time:.2f}s")
            else:
                summary_lines.append("    • 0-100 km/h: Not reached")
            summary_lines.append("")
        
        if has_tc_off:
            summary_lines.append("  TRACTION CONTROL OFF:")
            summary_lines.append(f"    • Max speed: {max(recorder.tc_off_speeds):.1f} km/h")
            summary_lines.append(f"    • Avg slip: {np.mean(recorder.tc_off_slips):.1f}%")
            summary_lines.append(f"    • Max slip: {max(recorder.tc_off_slips):.1f}%")
            if recorder.tc_off_0_100_time:
                summary_lines.append(f"    • 0-100 km/h: {recorder.tc_off_0_100_time:.2f}s")
            else:
                summary_lines.append("    • 0-100 km/h: Not reached")
            summary_lines.append("")
        
        # Winner analysis
        if has_tc_on and has_tc_off and recorder.tc_on_0_100_time and recorder.tc_off_0_100_time:
            diff = recorder.tc_off_0_100_time - recorder.tc_on_0_100_time
            if diff > 0:
                summary_lines.append(f"  ✓ TC ON was {diff:.2f}s FASTER to 100 km/h!")
                summary_lines.append("    (Less wheelspin = better traction)")
            else:
                summary_lines.append(f"  ✗ TC OFF was {-diff:.2f}s faster")
                summary_lines.append("    (But with more wheelspin)")
        
        summary_lines.append("")
        summary_lines.append("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━")
        
        summary_text = "\n".join(summary_lines)
        ax4.text(0.5, 0.5, summary_text, transform=ax4.transAxes,
                fontsize=12, fontfamily='monospace',
                verticalalignment='center', horizontalalignment='center',
                color='#e2e8f0',
                bbox=dict(boxstyle='round', facecolor='#2d3748', edgecolor='#4a5568', pad=1))
        
        plt.tight_layout(rect=[0, 0, 1, 0.96])
        
        # Turn off interactive mode to make plt.show() blocking
        plt.ioff()
        print("[*] Session Overview window opened. Close it to exit.")
        plt.show()


# ============================================================================
# LIVE PLOTTER - Real-time speed and wheel spin visualization
# ============================================================================
class LivePlotter:
    def __init__(self, max_points=500, update_interval=5):
        """
        Real-time plot showing vehicle speed and wheel speed over time.
        
        Args:
            max_points: Maximum data points to display (rolling window)
            update_interval: Update plot every N frames (for performance)
        """
        self.max_points = max_points
        self.update_interval = update_interval
        self.frame_count = 0
        
        # Data buffers
        self.times = deque(maxlen=max_points)
        self.vehicle_speeds = deque(maxlen=max_points)
        self.wheel_speeds = deque(maxlen=max_points)
        self.throttle_values = deque(maxlen=max_points)
        self.slip_ratios = deque(maxlen=max_points)
        
        # Setup matplotlib figure
        plt.ion()  # Interactive mode
        self.fig, (self.ax1, self.ax2) = plt.subplots(2, 1, figsize=(10, 7))
        self.fig.canvas.manager.set_window_title('Traction Control - Live Data')
        self.fig.patch.set_facecolor('#1a1f2e')
        
        # Style axes
        for ax in [self.ax1, self.ax2]:
            ax.set_facecolor('#242938')
            ax.tick_params(colors='#a0aec0')
            ax.xaxis.label.set_color('#a0aec0')
            ax.yaxis.label.set_color('#a0aec0')
            ax.title.set_color('#e2e8f0')
            for spine in ax.spines.values():
                spine.set_color('#4a5568')
            ax.grid(True, alpha=0.3, color='#4a5568')
        
        # Top plot: Speeds
        self.ax1.set_title('Vehicle Speed vs Wheel Speed', fontsize=14, fontweight='bold')
        self.ax1.set_ylabel('Speed (km/h)')
        self.ax1.set_ylim(0, 220)
        self.line_vehicle, = self.ax1.plot([], [], color='#48bb78', linewidth=2, label='Vehicle Speed')
        self.line_wheel, = self.ax1.plot([], [], color='#f56565', linewidth=2, label='Wheel Speed')
        self.ax1.legend(loc='upper left', facecolor='#2d3748', edgecolor='#4a5568', labelcolor='#e2e8f0')
        
        # Bottom plot: Throttle and Slip
        self.ax2.set_title('Throttle Input & Slip Ratio', fontsize=14, fontweight='bold')
        self.ax2.set_xlabel('Time (s)')
        self.ax2.set_ylabel('Throttle %', color='#4299e1')
        self.ax2.set_ylim(0, 110)
        self.line_throttle, = self.ax2.plot([], [], color='#4299e1', linewidth=2, label='Throttle')
        
        # Secondary y-axis for slip
        self.ax2b = self.ax2.twinx()
        self.ax2b.set_ylabel('Slip Ratio %', color='#ed8936')
        self.ax2b.set_ylim(0, 50)
        self.ax2b.tick_params(colors='#ed8936')
        self.ax2b.yaxis.label.set_color('#ed8936')
        self.line_slip, = self.ax2b.plot([], [], color='#ed8936', linewidth=2, linestyle='--', label='Slip')
        
        # Combined legend
        lines = [self.line_throttle, self.line_slip]
        labels = ['Throttle', 'Slip Ratio']
        self.ax2.legend(lines, labels, loc='upper left', facecolor='#2d3748', edgecolor='#4a5568', labelcolor='#e2e8f0')
        
        self.fig.tight_layout()
        plt.show(block=False)
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
    
    def update(self, time, vehicle_speed_kmh, wheel_speed_kmh, throttle, slip_ratio):
        """Add data point and update plot"""
        # Clamp slip ratio to realistic range for display
        slip_clamped = max(0.0, min(abs(slip_ratio), 1.0))
        
        # Store data
        self.times.append(time)
        self.vehicle_speeds.append(vehicle_speed_kmh)
        self.wheel_speeds.append(wheel_speed_kmh)
        self.throttle_values.append(throttle * 100)
        self.slip_ratios.append(slip_clamped * 100)  # Now capped at 100%
        
        self.frame_count += 1
        
        # Only update plot every N frames for performance
        if self.frame_count % self.update_interval != 0:
            return
        
        if len(self.times) < 2:
            return
        
        times_list = list(self.times)
        
        # Update speed lines
        self.line_vehicle.set_data(times_list, list(self.vehicle_speeds))
        self.line_wheel.set_data(times_list, list(self.wheel_speeds))
        
        # Update throttle/slip lines
        self.line_throttle.set_data(times_list, list(self.throttle_values))
        self.line_slip.set_data(times_list, list(self.slip_ratios))
        
        # Adjust x-axis
        xmin = max(0, times_list[-1] - 20)  # Show last 20 seconds
        xmax = max(20, times_list[-1] + 1)
        self.ax1.set_xlim(xmin, xmax)
        self.ax2.set_xlim(xmin, xmax)
        
        # Redraw
        try:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        except:
            pass  # Window might be closed
    
    def reset(self):
        """Clear all data"""
        self.times.clear()
        self.vehicle_speeds.clear()
        self.wheel_speeds.clear()
        self.throttle_values.clear()
        self.slip_ratios.clear()
        self.frame_count = 0
        
        for line in [self.line_vehicle, self.line_wheel, self.line_throttle, self.line_slip]:
            line.set_data([], [])
        
        self.ax1.set_xlim(0, 20)
        self.ax2.set_xlim(0, 20)
        
        try:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        except:
            pass
    
    def close(self):
        """Close the plot window"""
        plt.close(self.fig)


# ============================================================================
# COLOR PALETTE - Consistent theming
# ============================================================================
class Colors:
    # Backgrounds
    BG_DARK = (22, 27, 34)
    BG_PANEL = (30, 35, 44)
    BG_GAUGE = (38, 43, 54)
    
    # Accent colors - consistent usage
    PRIMARY = (66, 153, 225)      # Blue - primary/selected state
    SUCCESS = (72, 187, 120)      # Green - good/safe/enabled
    WARNING = (236, 201, 75)      # Yellow - caution
    DANGER = (245, 101, 101)      # Red - danger/high/disabled
    
    # Text
    TEXT_PRIMARY = (237, 242, 247)
    TEXT_SECONDARY = (160, 174, 192)
    TEXT_MUTED = (113, 128, 150)
    
    # Borders
    BORDER_LIGHT = (74, 85, 104)
    BORDER_DARK = (45, 55, 72)


# ============================================================================
# VISUALIZER - Clean, non-overlapping layout with all fixes applied
# ============================================================================
class Visualizer:
    def __init__(self, width=1000, height=680):
        pygame.init()
        self.width = width
        self.height = height
        self.screen = pygame.display.set_mode((width, height))
        pygame.display.set_caption("Sport Car Traction Control Simulator")
        self.clock = pygame.time.Clock()
        
        # Fonts - clear hierarchy
        self.font_title = pygame.font.Font(None, 36)
        self.font_large = pygame.font.Font(None, 52)
        self.font_medium = pygame.font.Font(None, 26)
        self.font_small = pygame.font.Font(None, 22)
        self.font_tiny = pygame.font.Font(None, 18)
        
        self._quit = False
        
        # Control state
        self.throttle = 0.0
        self.brake = 0.0
        self.tc_enabled = True
        self.reset_requested = False
        self.road_change = None
        
    def process_events(self):
        """Handle keyboard events"""
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self._quit = True
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self._quit = True
                elif event.key == pygame.K_t:
                    self.tc_enabled = not self.tc_enabled
                elif event.key == pygame.K_r:
                    self.reset_requested = True
                elif event.key == pygame.K_1:
                    self.road_change = 0.9
                elif event.key == pygame.K_2:
                    self.road_change = 0.5
                elif event.key == pygame.K_3:
                    self.road_change = 0.2
        
        # Continuous key states
        keys = pygame.key.get_pressed()
        
        if keys[pygame.K_SPACE]:
            self.throttle = 1.0
        elif keys[pygame.K_w] or keys[pygame.K_UP]:
            self.throttle = min(1.0, self.throttle + 0.04)
        else:
            self.throttle = max(0.0, self.throttle - 0.025)
        
        if keys[pygame.K_s] or keys[pygame.K_DOWN]:
            self.brake = min(1.0, self.brake + 0.08)
        else:
            self.brake = max(0.0, self.brake - 0.04)
        
        return self._quit
    
    def update(self, plant, controller, time):
        """Render the complete dashboard"""
        self.screen.fill(Colors.BG_DARK)
        
        # Main border
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (0, 0, self.width, self.height), 2)
        
        # === HEADER ===
        self._draw_header(time, controller.torque_cuts)
        
        # === ROW 1: Main gauges ===
        # Left: Speedometer
        self._draw_speedometer(plant.v * 3.6, 150, 240, 110)
        
        # Center: Slip Gauge (redesigned)
        target_slip = controller.slip_targets.get(controller.mode, 0.12)
        self._draw_slip_gauge(plant.slip_ratio, target_slip, 320, 110, 340, 220)
        
        # Right: Status Panel
        self._draw_status_panel(plant.mu, 700, 110, 270, 220)
        
        # === ROW 2: Controls and outputs ===
        # Left: Pedals
        self._draw_pedals(40, 380, 180, 140)
        
        # Center: Torque & Speed bars
        self._draw_output_bars(plant, controller, 240, 380, 340, 140)
        
        # Right: TC Control
        self._draw_tc_panel(610, 380, 360, 140)
        
        # === FOOTER ===
        self._draw_footer()
        
        pygame.display.flip()
        self.clock.tick(50)
    
    # ========================================================================
    # HEADER
    # ========================================================================
    def _draw_header(self, time, tc_cuts):
        """Title bar"""
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (0, 0, self.width, 55))
        pygame.draw.line(self.screen, Colors.BORDER_LIGHT, (0, 55), (self.width, 55), 1)
        
        title = self.font_title.render("TRACTION CONTROL SIMULATOR", True, Colors.TEXT_PRIMARY)
        self.screen.blit(title, (25, 15))
        
        # Stats on right
        stats = self.font_medium.render(f"Time: {time:.1f}s   |   TC Cuts: {tc_cuts}", True, Colors.TEXT_SECONDARY)
        stats_rect = stats.get_rect(right=self.width - 25, centery=28)
        self.screen.blit(stats, stats_rect)
    
    # ========================================================================
    # SPEEDOMETER - Clean design with digital readout INSIDE
    # ========================================================================
    def _draw_speedometer(self, speed_kmh, cx, cy, radius):
        """Vehicle speed gauge - clearly labeled"""
        # Panel
        panel = pygame.Rect(cx - radius - 25, cy - radius - 35, radius * 2 + 50, radius * 2 + 85)
        pygame.draw.rect(self.screen, Colors.BG_PANEL, panel, border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, panel, 2, border_radius=10)
        
        # Label - VEHICLE SPEED (clear distinction)
        label = self.font_medium.render("VEHICLE SPEED", True, Colors.TEXT_SECONDARY)
        label_rect = label.get_rect(center=(cx, cy - radius - 15))
        self.screen.blit(label, label_rect)
        
        # Gauge circle
        pygame.draw.circle(self.screen, Colors.BG_GAUGE, (cx, cy), radius)
        pygame.draw.circle(self.screen, Colors.BORDER_LIGHT, (cx, cy), radius, 2)
        
        max_speed = 200
        
        # Tick marks
        for spd in range(0, max_speed + 1, 20):
            angle = math.radians(-135 + (spd / max_speed) * 270)
            
            color = Colors.DANGER if spd >= 160 else Colors.TEXT_MUTED
            
            inner_r = radius - 15
            outer_r = radius - 5
            x1 = cx + inner_r * math.cos(angle)
            y1 = cy + inner_r * math.sin(angle)
            x2 = cx + outer_r * math.cos(angle)
            y2 = cy + outer_r * math.sin(angle)
            
            thickness = 2 if spd % 40 == 0 else 1
            pygame.draw.line(self.screen, color, (x1, y1), (x2, y2), thickness)
            
            # Numbers for major ticks
            if spd % 40 == 0:
                num_r = radius - 28
                nx = cx + num_r * math.cos(angle)
                ny = cy + num_r * math.sin(angle)
                num = self.font_tiny.render(str(spd), True, Colors.TEXT_MUTED)
                self.screen.blit(num, num.get_rect(center=(nx, ny)))
        
        # Needle
        clamped = min(speed_kmh, max_speed)
        angle = math.radians(-135 + (clamped / max_speed) * 270)
        needle_len = radius - 22
        nx = cx + needle_len * math.cos(angle)
        ny = cy + needle_len * math.sin(angle)
        
        pygame.draw.line(self.screen, Colors.DANGER, (cx, cy), (nx, ny), 3)
        
        # Center cap
        pygame.draw.circle(self.screen, Colors.BORDER_LIGHT, (cx, cy), 12)
        pygame.draw.circle(self.screen, Colors.BG_GAUGE, (cx, cy), 8)
        pygame.draw.circle(self.screen, Colors.DANGER, (cx, cy), 4)
        
        # Digital readout INSIDE gauge bottom
        speed_text = self.font_large.render(f"{int(speed_kmh)}", True, Colors.TEXT_PRIMARY)
        self.screen.blit(speed_text, speed_text.get_rect(center=(cx, cy + 32)))
        
        unit = self.font_tiny.render("km/h", True, Colors.TEXT_MUTED)
        self.screen.blit(unit, unit.get_rect(center=(cx, cy + 52)))
    
    # ========================================================================
    # SLIP GAUGE - Redesigned with continuous bar and target marker
    # ========================================================================
    def _draw_slip_gauge(self, slip, target_slip, x, y, width, height):
        """Slip display with clear visualization"""
        # Panel
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (x, y, width, height), border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (x, y, width, height), 2, border_radius=10)
        
        # Title
        title = self.font_medium.render("WHEEL SLIP", True, Colors.TEXT_SECONDARY)
        self.screen.blit(title, title.get_rect(center=(x + width // 2, y + 22)))
        
        slip_pct = abs(slip) * 100
        
        # Determine status
        if slip > target_slip + 0.08:
            status, color = "WHEELSPIN!", Colors.DANGER
        elif slip > target_slip + 0.03:
            status, color = "TC ACTIVE", Colors.WARNING
        else:
            status, color = "GRIP OK", Colors.SUCCESS
        
        # Large percentage
        pct = self.font_large.render(f"{slip_pct:.1f}%", True, color)
        self.screen.blit(pct, pct.get_rect(center=(x + width // 2, y + 65)))
        
        # Status
        stat = self.font_medium.render(status, True, color)
        self.screen.blit(stat, stat.get_rect(center=(x + width // 2, y + 100)))
        
        # === CONTINUOUS SLIP BAR ===
        bar_x = x + 25
        bar_y = y + 130
        bar_w = width - 50
        bar_h = 28
        
        # Background
        pygame.draw.rect(self.screen, Colors.BG_GAUGE, (bar_x, bar_y, bar_w, bar_h), border_radius=5)
        
        # Fill
        max_display = 0.35
        fill_ratio = min(abs(slip) / max_display, 1.0)
        fill_w = int(fill_ratio * bar_w)
        
        if fill_w > 0:
            if slip > target_slip + 0.05:
                fill_color = Colors.DANGER
            elif slip > target_slip:
                fill_color = Colors.WARNING
            else:
                fill_color = Colors.SUCCESS
            pygame.draw.rect(self.screen, fill_color, (bar_x, bar_y, fill_w, bar_h), border_radius=5)
        
        # Target marker (vertical line)
        target_x = bar_x + int((target_slip / max_display) * bar_w)
        pygame.draw.line(self.screen, Colors.TEXT_PRIMARY, (target_x, bar_y - 6), (target_x, bar_y + bar_h + 6), 3)
        
        # Triangle marker above target line
        pygame.draw.polygon(self.screen, Colors.TEXT_PRIMARY, [
            (target_x, bar_y - 6),
            (target_x - 6, bar_y - 14),
            (target_x + 6, bar_y - 14)
        ])
        
        # Border
        pygame.draw.rect(self.screen, Colors.BORDER_LIGHT, (bar_x, bar_y, bar_w, bar_h), 2, border_radius=5)
        
        # Scale labels
        labels = [(0, "0%"), (0.1, "10%"), (0.2, "20%"), (0.3, "30%")]
        for val, txt in labels:
            lx = bar_x + int((val / max_display) * bar_w)
            pygame.draw.line(self.screen, Colors.TEXT_MUTED, (lx, bar_y + bar_h), (lx, bar_y + bar_h + 4), 1)
            lbl = self.font_tiny.render(txt, True, Colors.TEXT_MUTED)
            self.screen.blit(lbl, lbl.get_rect(center=(lx, bar_y + bar_h + 15)))
        
        # Target label
        target_lbl = self.font_tiny.render(f"Target: {target_slip*100:.0f}%", True, Colors.TEXT_SECONDARY)
        self.screen.blit(target_lbl, target_lbl.get_rect(center=(x + width // 2, y + height - 18)))
    
    # ========================================================================
    # STATUS PANEL - Road condition + Quick settings
    # ========================================================================
    def _draw_status_panel(self, mu, x, y, width, height):
        """Road conditions and settings"""
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (x, y, width, height), border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (x, y, width, height), 2, border_radius=10)
        
        # Title
        title = self.font_medium.render("ROAD CONDITIONS", True, Colors.TEXT_SECONDARY)
        self.screen.blit(title, title.get_rect(center=(x + width // 2, y + 22)))
        
        # Current road display
        if mu >= 0.8:
            road, road_color = "DRY ASPHALT", Colors.SUCCESS
        elif mu >= 0.4:
            road, road_color = "WET SURFACE", Colors.PRIMARY
        else:
            road, road_color = "ICY ROAD", Colors.WARNING
        
        # Road indicator box
        box = pygame.Rect(x + 20, y + 45, width - 40, 50)
        pygame.draw.rect(self.screen, Colors.BG_GAUGE, box, border_radius=8)
        pygame.draw.rect(self.screen, road_color, box, 2, border_radius=8)
        
        road_text = self.font_medium.render(road, True, road_color)
        self.screen.blit(road_text, road_text.get_rect(center=(x + width // 2, y + 62)))
        
        mu_text = self.font_tiny.render(f"Friction coefficient: μ = {mu:.2f}", True, Colors.TEXT_MUTED)
        self.screen.blit(mu_text, mu_text.get_rect(center=(x + width // 2, y + 82)))
        
        # Road selection buttons
        btn_y = y + 115
        btn_w, btn_h = 75, 35
        spacing = 10
        total_w = btn_w * 3 + spacing * 2
        start_x = x + (width - total_w) // 2
        
        options = [("DRY", 0.9, "1"), ("WET", 0.5, "2"), ("ICE", 0.2, "3")]
        
        for i, (label, friction, key) in enumerate(options):
            bx = start_x + i * (btn_w + spacing)
            rect = pygame.Rect(bx, btn_y, btn_w, btn_h)
            
            selected = abs(mu - friction) < 0.1
            
            if selected:
                pygame.draw.rect(self.screen, Colors.PRIMARY, rect, border_radius=6)
                txt_color = Colors.BG_DARK
            else:
                pygame.draw.rect(self.screen, Colors.BG_GAUGE, rect, border_radius=6)
                pygame.draw.rect(self.screen, Colors.BORDER_LIGHT, rect, 1, border_radius=6)
                txt_color = Colors.TEXT_SECONDARY
            
            btn_txt = self.font_small.render(label, True, txt_color)
            self.screen.blit(btn_txt, btn_txt.get_rect(center=(bx + btn_w // 2, btn_y + btn_h // 2 - 1)))
            
            key_txt = self.font_tiny.render(f"[{key}]", True, Colors.TEXT_MUTED if not selected else Colors.BG_PANEL)
            self.screen.blit(key_txt, key_txt.get_rect(center=(bx + btn_w // 2, btn_y + btn_h + 12)))
        
        # Quick TC status at bottom
        tc_y = y + height - 25
        if self.tc_enabled:
            tc_str = "● TC Enabled"
            tc_col = Colors.SUCCESS
        else:
            tc_str = "○ TC Disabled"
            tc_col = Colors.DANGER
        
        tc_txt = self.font_small.render(tc_str, True, tc_col)
        self.screen.blit(tc_txt, tc_txt.get_rect(center=(x + width // 2, tc_y)))
    
    # ========================================================================
    # PEDALS
    # ========================================================================
    def _draw_pedals(self, x, y, width, height):
        """Throttle and brake pedals"""
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (x, y, width, height), border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (x, y, width, height), 2, border_radius=10)
        
        title = self.font_medium.render("PEDALS", True, Colors.TEXT_SECONDARY)
        self.screen.blit(title, (x + 15, y + 10))
        
        # Pedal dimensions
        pw, ph = 55, 75
        py = y + 45
        
        # Throttle
        self._draw_pedal(x + 25, py, pw, ph, self.throttle, "GAS", Colors.SUCCESS, "W/↑")
        
        # Brake
        self._draw_pedal(x + 100, py, pw, ph, self.brake, "BRAKE", Colors.DANGER, "S/↓")
    
    def _draw_pedal(self, x, y, w, h, value, label, color, hint):
        """Single pedal"""
        # Background
        pygame.draw.rect(self.screen, Colors.BG_GAUGE, (x, y, w, h), border_radius=6)
        
        # Fill
        fill_h = int(value * h)
        if fill_h > 0:
            pygame.draw.rect(self.screen, color, (x, y + h - fill_h, w, fill_h), border_radius=6)
        
        # Border
        pygame.draw.rect(self.screen, color, (x, y, w, h), 2, border_radius=6)
        
        # Percentage
        pct = self.font_small.render(f"{int(value * 100)}%", True, Colors.TEXT_PRIMARY)
        self.screen.blit(pct, pct.get_rect(center=(x + w // 2, y + h // 2)))
        
        # Label above
        lbl = self.font_tiny.render(label, True, color)
        self.screen.blit(lbl, lbl.get_rect(center=(x + w // 2, y - 10)))
        
        # Hint below
        hnt = self.font_tiny.render(f"[{hint}]", True, Colors.TEXT_MUTED)
        self.screen.blit(hnt, hnt.get_rect(center=(x + w // 2, y + h + 12)))
    
    # ========================================================================
    # OUTPUT BARS - Torque and Wheel Speed
    # ========================================================================
    def _draw_output_bars(self, plant, controller, x, y, width, height):
        """Engine torque and wheel speed"""
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (x, y, width, height), border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (x, y, width, height), 2, border_radius=10)
        
        bar_x = x + 15
        bar_w = width - 30
        bar_h = 22
        
        # TORQUE
        ty = y + 18
        torque = controller.torque_cmd
        
        lbl = self.font_small.render(f"ENGINE TORQUE: {torque:.0f} N·m", True, Colors.TEXT_SECONDARY)
        self.screen.blit(lbl, (bar_x, ty))
        
        bar_y = ty + 22
        pygame.draw.rect(self.screen, Colors.BG_GAUGE, (bar_x, bar_y, bar_w, bar_h), border_radius=4)
        
        fill_w = int((torque / 400) * bar_w)
        if fill_w > 0:
            ratio = torque / 400
            color = Colors.SUCCESS if ratio < 0.5 else (Colors.WARNING if ratio < 0.8 else Colors.DANGER)
            pygame.draw.rect(self.screen, color, (bar_x, bar_y, fill_w, bar_h), border_radius=4)
        
        pygame.draw.rect(self.screen, Colors.BORDER_LIGHT, (bar_x, bar_y, bar_w, bar_h), 1, border_radius=4)
        
        # WHEEL SPEED
        wy = y + 75
        ws = plant.wheel_speed * 3.6
        vs = plant.v * 3.6
        
        # Show difference if slipping
        slip_diff = ws - vs
        if abs(slip_diff) > 2:
            diff_str = f"(+{slip_diff:.0f} slip)"
            lbl = self.font_small.render(f"WHEEL SPEED: {ws:.0f} km/h {diff_str}", True, Colors.TEXT_SECONDARY)
        else:
            lbl = self.font_small.render(f"WHEEL SPEED: {ws:.0f} km/h", True, Colors.TEXT_SECONDARY)
        self.screen.blit(lbl, (bar_x, wy))
        
        bar_y = wy + 22
        pygame.draw.rect(self.screen, Colors.BG_GAUGE, (bar_x, bar_y, bar_w, bar_h), border_radius=4)
        
        fill_w = int((min(ws, 220) / 220) * bar_w)
        if fill_w > 0:
            pygame.draw.rect(self.screen, Colors.PRIMARY, (bar_x, bar_y, fill_w, bar_h), border_radius=4)
        
        pygame.draw.rect(self.screen, Colors.BORDER_LIGHT, (bar_x, bar_y, bar_w, bar_h), 1, border_radius=4)
    
    # ========================================================================
    # TC PANEL
    # ========================================================================
    def _draw_tc_panel(self, x, y, width, height):
        """Traction control toggle"""
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (x, y, width, height), border_radius=10)
        pygame.draw.rect(self.screen, Colors.BORDER_DARK, (x, y, width, height), 2, border_radius=10)
        
        title = self.font_medium.render("TRACTION CONTROL SYSTEM", True, Colors.TEXT_SECONDARY)
        self.screen.blit(title, title.get_rect(center=(x + width // 2, y + 22)))
        
        # Status button
        btn_w, btn_h = 140, 55
        btn_x = x + (width - btn_w) // 2
        btn_y = y + 45
        
        if self.tc_enabled:
            btn_color = Colors.SUCCESS
            btn_text = "ON"
            desc = "System monitoring wheel slip"
        else:
            btn_color = Colors.DANGER
            btn_text = "OFF"
            desc = "No slip intervention active"
        
        pygame.draw.rect(self.screen, btn_color, (btn_x, btn_y, btn_w, btn_h), border_radius=10)
        pygame.draw.rect(self.screen, Colors.TEXT_PRIMARY, (btn_x, btn_y, btn_w, btn_h), 2, border_radius=10)
        
        txt = self.font_large.render(btn_text, True, Colors.TEXT_PRIMARY)
        self.screen.blit(txt, txt.get_rect(center=(btn_x + btn_w // 2, btn_y + btn_h // 2)))
        
        # Description
        desc_txt = self.font_tiny.render(desc, True, Colors.TEXT_MUTED)
        self.screen.blit(desc_txt, desc_txt.get_rect(center=(x + width // 2, y + 112)))
        
        # Key hint
        hint = self.font_small.render("Press [T] to toggle", True, Colors.TEXT_MUTED)
        self.screen.blit(hint, hint.get_rect(center=(x + width // 2, y + height - 15)))
    
    # ========================================================================
    # FOOTER
    # ========================================================================
    def _draw_footer(self):
        """Controls help"""
        fy = self.height - 40
        pygame.draw.rect(self.screen, Colors.BG_PANEL, (0, fy, self.width, 40))
        pygame.draw.line(self.screen, Colors.BORDER_DARK, (0, fy), (self.width, fy), 1)
        
        help_text = "[SPACE] Full Throttle   |   [R] Reset   |   [1/2/3] Road Condition   |   [T] Toggle TC   |   [ESC] Quit"
        txt = self.font_small.render(help_text, True, Colors.TEXT_SECONDARY)
        self.screen.blit(txt, txt.get_rect(center=(self.width // 2, fy + 20)))
    
    # ========================================================================
    # UTILITY
    # ========================================================================
    def should_quit(self):
        return self._quit
    
    def get_inputs(self):
        return {
            'throttle': self.throttle,
            'brake': self.brake,
            'tc_enabled': self.tc_enabled,
            'reset': self.reset_requested,
            'road_change': self.road_change
        }
    
    def clear_requests(self):
        self.reset_requested = False
        self.road_change = None
    
    def close(self):
        pygame.quit()


# ============================================================================
# MAIN
# ============================================================================
def main():
    print("=" * 60)
    print("SPORT CAR TRACTION CONTROL SIMULATOR")
    print("=" * 60)
    print("\nControls:")
    print("  [W] or [↑]  : Accelerate")
    print("  [S] or [↓]  : Brake")
    print("  [SPACE]     : Full throttle")
    print("  [T]         : Toggle TC ON/OFF")
    print("  [R]         : Reset car")
    print("  [1/2/3]     : Road (Dry/Wet/Ice)")
    print("  [ESC]       : Quit")
    print("=" * 60)
    print("\nTIP: Test acceleration with TC ON, then reset and try TC OFF")
    print("     to see the difference in the Session Overview!")
    print("\n[!] A separate plot window will show real-time data.")
    print("[!] Session Overview will appear when you quit (ESC).")
    print("=" * 60)
    
    # Initialize
    plant = VehiclePlant(mass=300.0, wheel_radius=0.33, mu=0.9, dt=0.02)
    controller = TractionController(mode=TractionController.RACE)
    sensors = Sensors(plant, noise_stddev=0.0)
    visualizer = Visualizer(width=1000, height=680)
    plotter = LivePlotter(max_points=500, update_interval=3)
    recorder = SessionRecorder()
    
    dt = plant.dt
    tick = 0
    
    while not visualizer.should_quit():
        visualizer.process_events()
        inputs = visualizer.get_inputs()
        
        # Reset
        if inputs['reset']:
            plant.reset()
            controller.reset()
            plotter.reset()
            # Note: Don't reset recorder - we want to keep data for comparison!
            visualizer.clear_requests()
            tick = 0
            continue
        
        # Road change
        if inputs['road_change'] is not None:
            plant.mu = inputs['road_change']
            visualizer.clear_requests()
        
        # TC state
        controller.set_tc_enabled(inputs['tc_enabled'])
        
        # Brake vs throttle
        if inputs['brake'] > 0.1:
            controller.set_external_throttle(0)
            brake_force = inputs['brake'] * 3000
            plant.v = max(0, plant.v - (brake_force / plant.mass) * dt)
            plant.omega = max(0, plant.omega - (brake_force * plant.wheel_radius / plant.I_wheel) * dt)
        else:
            controller.set_external_throttle(inputs['throttle'])
        
        # Sensors
        v_meas = sensors.read_vehicle_speed()
        ws_meas = sensors.read_wheel_speed()
        
        # Controller
        torque_cmd = controller.step(v_meas, ws_meas, dt)
        
        # Physics (if not braking)
        if inputs['brake'] <= 0.1:
            plant.step(torque_cmd)
        
        # Record session data for overview
        recorder.record(
            time=tick * dt,
            speed_kmh=plant.v * 3.6,
            slip_ratio=plant.slip_ratio,
            tc_enabled=inputs['tc_enabled'],
            throttle=inputs['throttle']
        )
        
        # Render
        visualizer.update(plant, controller, tick * dt)
        
        # Update live plot
        plotter.update(
            time=tick * dt,
            vehicle_speed_kmh=plant.v * 3.6,
            wheel_speed_kmh=plant.wheel_speed * 3.6,
            throttle=inputs['throttle'],
            slip_ratio=plant.slip_ratio
        )
        
        tick += 1
    
    visualizer.close()
    plotter.close()
    
    print("\n" + "=" * 60)
    print("Session ended.")
    print(f"  Final speed: {plant.v * 3.6:.1f} km/h")
    print(f"  TC interventions: {controller.torque_cuts}")
    print("=" * 60)
    
    # Show session overview
    print("\n[*] Generating Session Overview...")
    SessionOverview.show(recorder)


if __name__ == "__main__":
    main()
