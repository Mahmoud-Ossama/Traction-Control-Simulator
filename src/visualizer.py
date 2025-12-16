"""
Visualizer: Enhanced Pygame real-time dashboard for sport car traction control simulation.
Features: Speedometer, mode indicator, slip gauge, torque bar, particle effects, glow effects.
Interactive controls: Throttle slider, TC toggle, reset button, mode selection.
"""
import pygame
import math
import random


class Visualizer:
    def __init__(self, width=1200, height=800, target_fps=50):
        pygame.init()
        self.width = width
        self.height = height
        self.screen = pygame.display.set_mode((width, height))
        pygame.display.set_caption("Sport Car Traction + Launch Control - CPS Demo")
        self.clock = pygame.time.Clock()
        self.target_fps = target_fps
        
        # Fonts
        self.font_title = pygame.font.Font(None, 48)
        self.font_large = pygame.font.Font(None, 36)
        self.font = pygame.font.Font(None, 28)
        self.font_small = pygame.font.Font(None, 22)
        
        self._quit = False
        self.particles = []  # For visual effects when slip is high
        
        # Interactive controls state
        self.throttle_position = 0.0  # 0.0 to 1.0
        self.traction_control_enabled = True
        self.user_throttle_active = False  # True when user is controlling throttle
        self.reset_requested = False
        self.mode_change_requested = None  # Will hold the requested mode
        
        # UI element rects for click detection
        self.throttle_rect = pygame.Rect(0, 0, 0, 0)
        self.tc_button_rect = pygame.Rect(0, 0, 0, 0)
        self.reset_button_rect = pygame.Rect(0, 0, 0, 0)
        self.mode_buttons = {}  # mode_name: rect
        
        # Dragging state
        self._dragging_throttle = False
        
    def should_quit(self):
        return self._quit
    
    def process_events(self):
        """Process all pygame events and update control states"""
        mouse_pos = pygame.mouse.get_pos()
        
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                self._quit = True
            if event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    self._quit = True
                # Keyboard shortcuts
                elif event.key == pygame.K_t:
                    self.traction_control_enabled = not self.traction_control_enabled
                elif event.key == pygame.K_r:
                    self.reset_requested = True
                elif event.key == pygame.K_UP:
                    self.throttle_position = min(1.0, self.throttle_position + 0.1)
                    self.user_throttle_active = True
                elif event.key == pygame.K_DOWN:
                    self.throttle_position = max(0.0, self.throttle_position - 0.1)
                elif event.key == pygame.K_SPACE:
                    self.throttle_position = 1.0  # Full throttle
                    self.user_throttle_active = True
                elif event.key == pygame.K_1:
                    self.mode_change_requested = "LAUNCH"
                elif event.key == pygame.K_2:
                    self.mode_change_requested = "RACE"
                elif event.key == pygame.K_3:
                    self.mode_change_requested = "WET"
            
            if event.type == pygame.KEYUP:
                if event.key == pygame.K_SPACE:
                    self.throttle_position = 0.0  # Release throttle
            
            if event.type == pygame.MOUSEBUTTONDOWN:
                if event.button == 1:  # Left click
                    # Check throttle slider
                    if self.throttle_rect.collidepoint(mouse_pos):
                        self._dragging_throttle = True
                        self._update_throttle_from_mouse(mouse_pos)
                    # Check TC toggle button
                    elif self.tc_button_rect.collidepoint(mouse_pos):
                        self.traction_control_enabled = not self.traction_control_enabled
                    # Check reset button
                    elif self.reset_button_rect.collidepoint(mouse_pos):
                        self.reset_requested = True
                    # Check mode buttons
                    else:
                        for mode, rect in self.mode_buttons.items():
                            if rect.collidepoint(mouse_pos):
                                self.mode_change_requested = mode
                                break
            
            if event.type == pygame.MOUSEBUTTONUP:
                if event.button == 1:
                    self._dragging_throttle = False
            
            if event.type == pygame.MOUSEMOTION:
                if self._dragging_throttle:
                    self._update_throttle_from_mouse(mouse_pos)
        
        return self._quit
    
    def _update_throttle_from_mouse(self, mouse_pos):
        """Update throttle position based on mouse position on slider"""
        if self.throttle_rect.width > 0:
            # Vertical slider - top is max, bottom is min
            relative_y = mouse_pos[1] - self.throttle_rect.top
            self.throttle_position = 1.0 - (relative_y / self.throttle_rect.height)
            self.throttle_position = max(0.0, min(1.0, self.throttle_position))
            self.user_throttle_active = True
    
    def update(self, plant, controller, tick, time):
        """Render one frame"""
        # Process events first
        self.process_events()
        
        # Dynamic background based on mode
        bg_color = self._get_bg_color(controller.mode, plant.mu)
        self.screen.fill(bg_color)
        
        # Draw decorative border
        self._draw_border()
        
        # Title bar
        self._draw_title(controller.mode, self.width // 2, 45)
        
        # Main displays
        speed_kmh = plant.v * 3.6
        self._draw_speedometer(speed_kmh, 180, 280, 130)  # Left side
        self._draw_mode_indicator(controller.mode, 750, 120, 180, 100)  # Right side
        
        # Control panel (right side)
        self._draw_control_panel(380, 140, controller)
        
        # Road condition indicator
        self._draw_road_condition(plant.mu, 750, 240, 180, 55)
        
        # Throttle slider (vertical, right side)
        self._draw_throttle_slider(1050, 140, 60, 250)
        
        # Slip ratio gauge (center, with glow if high)
        target_slip = controller.slip_targets[controller.mode]
        is_slip_high = plant.slip_ratio > target_slip + 0.05
        self._draw_slip_gauge(plant.slip_ratio, target_slip, 80, 480, 850, 50, is_slip_high)
        
        # TC status indicator
        self._draw_tc_status(950, 480, 150, 50)
        
        # Torque bar with gradient
        self._draw_torque_bar(controller.torque_cmd, 80, 590, 400, 45)
        
        # Wheel speed display
        self._draw_wheel_speed(plant.wheel_speed * 3.6, 540, 590, 400, 45)
        
        # Info panel (bottom)
        self._draw_info_panel(plant, controller, tick, time, 80, 700)
        
        # Keyboard shortcuts help
        self._draw_help_text(80, 740)
        
        # Particle effects when slipping
        if is_slip_high:
            self._spawn_particles(180, 280)
        self._update_particles()
        
        pygame.display.flip()
        self.clock.tick(self.target_fps)
    
    def _get_bg_color(self, mode, mu):
        """Dynamic background color based on conditions"""
        if mode == "FAULT":
            return (45, 20, 25)  # Dark red tint
        elif mu > 0.7:
            return (20, 25, 35)  # Dark blue (dry)
        else:
            return (18, 22, 28)  # Darker (wet)
    
    def _draw_border(self):
        """Draw decorative border around the dashboard"""
        # Outer border
        pygame.draw.rect(self.screen, (60, 70, 90), (0, 0, self.width, self.height), 4, border_radius=0)
        # Inner accent
        pygame.draw.rect(self.screen, (40, 50, 70), (8, 8, self.width - 16, self.height - 16), 2, border_radius=0)
    
    def _draw_road_condition(self, mu, x, y, width, height):
        """Display current road condition based on friction coefficient"""
        # Determine road condition
        if mu >= 0.8:
            condition = "DRY"
            color = (100, 200, 100)
        elif mu >= 0.5:
            condition = "WET"
            color = (100, 150, 255)
        else:
            condition = "ICY"
            color = (150, 220, 255)
        
        # Background box
        rect = pygame.Rect(x, y, width, height)
        pygame.draw.rect(self.screen, (35, 40, 50), rect, border_radius=8)
        pygame.draw.rect(self.screen, color, rect, 3, border_radius=8)
        
        # Road condition text
        cond_text = self.font.render(f"ROAD: {condition}", True, color)
        cond_rect = cond_text.get_rect(center=(x + width//2, y + height//2 - 8))
        self.screen.blit(cond_text, cond_rect)
        
        # Friction value
        mu_text = self.font_small.render(f"μ = {mu:.2f}", True, (180, 180, 180))
        mu_rect = mu_text.get_rect(center=(x + width//2, y + height//2 + 14))
        self.screen.blit(mu_text, mu_rect)
    
    def _draw_title(self, mode, x, y):
        """Title bar with mode"""
        title = self.font_title.render("SPORT CAR TRACTION CONTROL", True, (255, 255, 255))
        title_rect = title.get_rect(center=(x, y))
        self.screen.blit(title, title_rect)
        
        # Subtitle with accent line
        subtitle = self.font_small.render("Cyber-Physical System Demo  |  Launch Control Simulator", True, (180, 180, 180))
        subtitle_rect = subtitle.get_rect(center=(x, y + 32))
        self.screen.blit(subtitle, subtitle_rect)
        
        # Decorative line under title
        line_width = 400
        pygame.draw.line(self.screen, (80, 100, 140), (x - line_width//2, y + 50), (x + line_width//2, y + 50), 2)
    
    def _draw_mode_indicator(self, mode, x, y, width, height):
        """Enhanced mode display with glow effect - sport car style"""
        colors = {
            "LAUNCH": (0, 230, 120),
            "RACE": (60, 140, 255),
            "WET": (255, 180, 30),
            "FAULT": (255, 70, 70),
        }
        mode_descriptions = {
            "LAUNCH": "Maximum Acceleration",
            "RACE": "Balanced Control",
            "WET": "Low Grip Mode",
            "FAULT": "SAFETY OVERRIDE",
        }
        color = colors.get(mode, (200, 200, 200))
        desc = mode_descriptions.get(mode, "")
        
        # Glow effect (multiple overlapping rects with transparency)
        glow_surface = pygame.Surface((width + 30, height + 30), pygame.SRCALPHA)
        for i in range(4):
            alpha = 50 - i * 12
            glow_color = (*color, alpha)
            pygame.draw.rect(glow_surface, glow_color, (i * 4, i * 4, width + (8 - i * 2) * 4, height + (8 - i * 2) * 4), border_radius=16)
        self.screen.blit(glow_surface, (x - 15, y - 15))
        
        # Dark background box
        bg_rect = pygame.Rect(x - 2, y - 2, width + 4, height + 4)
        pygame.draw.rect(self.screen, (20, 25, 35), bg_rect, border_radius=14)
        
        # Main colored box
        rect = pygame.Rect(x, y, width, height)
        pygame.draw.rect(self.screen, color, rect, border_radius=12)
        pygame.draw.rect(self.screen, (255, 255, 255), rect, 3, border_radius=12)
        
        # Mode text (larger)
        mode_text = self.font_large.render(mode, True, (0, 0, 0))
        mode_rect = mode_text.get_rect(center=(x + width//2, y + height//2 - 18))
        self.screen.blit(mode_text, mode_rect)
        
        # Mode description
        desc_text = self.font_small.render(desc, True, (40, 40, 40))
        desc_rect = desc_text.get_rect(center=(x + width//2, y + height//2 + 8))
        self.screen.blit(desc_text, desc_rect)
        
        # "DRIVE MODE" label at bottom
        label = self.font_small.render("DRIVE MODE", True, (20, 20, 20))
        label_rect = label.get_rect(center=(x + width//2, y + height - 18))
        self.screen.blit(label, label_rect)
    
    def _draw_speedometer(self, speed_kmh, cx, cy, radius):
        """Analog speedometer with needle and tick marks - sport car style"""
        # Outer glow
        glow_surface = pygame.Surface((radius * 3, radius * 3), pygame.SRCALPHA)
        for i in range(5):
            alpha = 35 - i * 6
            pygame.draw.circle(glow_surface, (80, 130, 220, alpha), (radius * 1.5, radius * 1.5), radius + i * 10, 4)
        self.screen.blit(glow_surface, (cx - radius * 1.5, cy - radius * 1.5))
        
        # Dial background with gradient effect
        pygame.draw.circle(self.screen, (30, 35, 45), (cx, cy), radius)
        pygame.draw.circle(self.screen, (50, 55, 70), (cx, cy), radius - 5, 3)
        pygame.draw.circle(self.screen, (200, 210, 230), (cx, cy), radius, 3)
        
        # Tick marks with numbers
        for speed in range(0, 301, 30):
            angle_deg = -135 + (speed / 300.0) * 270
            angle_rad = math.radians(angle_deg)
            
            # Major tick marks
            start_r = radius - 18
            end_r = radius - 6
            start_x = cx + start_r * math.cos(angle_rad)
            start_y = cy + start_r * math.sin(angle_rad)
            end_x = cx + end_r * math.cos(angle_rad)
            end_y = cy + end_r * math.sin(angle_rad)
            tick_color = (255, 100, 100) if speed >= 240 else (200, 200, 200)
            pygame.draw.line(self.screen, tick_color, (start_x, start_y), (end_x, end_y), 3)
            
            # Speed numbers
            if speed % 60 == 0:
                num_r = radius - 32
                num_x = cx + num_r * math.cos(angle_rad)
                num_y = cy + num_r * math.sin(angle_rad)
                num_text = self.font_small.render(str(speed), True, (180, 180, 180))
                num_rect = num_text.get_rect(center=(num_x, num_y))
                self.screen.blit(num_text, num_rect)
        
        # Minor tick marks
        for speed in range(0, 301, 15):
            if speed % 30 != 0:
                angle_deg = -135 + (speed / 300.0) * 270
                angle_rad = math.radians(angle_deg)
                start_r = radius - 12
                end_r = radius - 6
                start_x = cx + start_r * math.cos(angle_rad)
                start_y = cy + start_r * math.sin(angle_rad)
                end_x = cx + end_r * math.cos(angle_rad)
                end_y = cy + end_r * math.sin(angle_rad)
                pygame.draw.line(self.screen, (120, 120, 120), (start_x, start_y), (end_x, end_y), 1)
        
        # Needle (red with glow)
        max_speed = 300.0
        angle_deg = -135 + (min(speed_kmh, max_speed) / max_speed) * 270
        angle_rad = math.radians(angle_deg)
        needle_len = radius - 25
        end_x = cx + needle_len * math.cos(angle_rad)
        end_y = cy + needle_len * math.sin(angle_rad)
        
        # Needle shadow/glow
        for offset in range(4, 0, -1):
            shadow_end_x = end_x + offset
            shadow_end_y = end_y + offset
            pygame.draw.line(self.screen, (120, 0, 0), (cx, cy), (shadow_end_x, shadow_end_y), 7)
        
        pygame.draw.line(self.screen, (255, 60, 60), (cx, cy), (end_x, end_y), 5)
        pygame.draw.line(self.screen, (255, 150, 150), (cx, cy), (end_x, end_y), 2)
        
        # Center hub with metallic effect
        pygame.draw.circle(self.screen, (180, 180, 190), (cx, cy), 15)
        pygame.draw.circle(self.screen, (100, 100, 110), (cx, cy), 11)
        pygame.draw.circle(self.screen, (60, 60, 70), (cx, cy), 7)
        
        # Speed readout with background
        readout_rect = pygame.Rect(cx - 45, cy + radius + 15, 90, 40)
        pygame.draw.rect(self.screen, (25, 30, 40), readout_rect, border_radius=6)
        pygame.draw.rect(self.screen, (80, 90, 110), readout_rect, 2, border_radius=6)
        
        speed_text = self.font_large.render(f"{speed_kmh:.0f}", True, (255, 255, 255))
        speed_rect = speed_text.get_rect(center=(cx, cy + radius + 28))
        self.screen.blit(speed_text, speed_rect)
        
        label = self.font_small.render("km/h", True, (150, 150, 150))
        label_rect = label.get_rect(center=(cx, cy + radius + 48))
        self.screen.blit(label, label_rect)
    
    def _draw_slip_gauge(self, slip, target_slip, x, y, width, height, is_high):
        """Horizontal slip ratio gauge with target zone"""
        # Background
        pygame.draw.rect(self.screen, (30, 35, 40), (x, y, width, height), border_radius=8)
        
        # Target zone (green band)
        max_slip_display = 0.5
        target_center = (target_slip / max_slip_display) * width
        target_width = (0.05 / max_slip_display) * width
        target_rect = pygame.Rect(x + target_center - target_width//2, y, target_width, height)
        pygame.draw.rect(self.screen, (0, 180, 80), target_rect)
        
        # Current slip fill
        slip_clamped = max(0.0, min(slip, max_slip_display))
        slip_width = (slip_clamped / max_slip_display) * width
        
        # Gradient color based on slip level
        if slip > target_slip + 0.05:
            color = (255, 80, 80)  # Red
        elif slip > target_slip:
            color = (255, 200, 50)  # Yellow
        else:
            color = (80, 150, 255)  # Blue
        
        pygame.draw.rect(self.screen, color, (x, y, slip_width, height))
        
        # Glow effect if slip is high
        if is_high:
            glow_surface = pygame.Surface((width + 40, height + 40), pygame.SRCALPHA)
            pygame.draw.rect(glow_surface, (255, 0, 0, 50), (0, 0, width + 40, height + 40), border_radius=10)
            self.screen.blit(glow_surface, (x - 20, y - 20))
        
        # Border
        pygame.draw.rect(self.screen, (255, 255, 255), (x, y, width, height), 3, border_radius=8)
        
        # Label and value
        label = self.font.render(f"SLIP RATIO: {slip:.3f}", True, (255, 255, 255))
        self.screen.blit(label, (x, y - 35))
        
        target_label = self.font_small.render(f"Target: {target_slip:.2f}", True, (150, 150, 150))
        self.screen.blit(target_label, (x + width - 150, y - 35))
    
    def _draw_torque_bar(self, torque, x, y, width, height):
        """Torque bar with gradient fill"""
        # Background
        pygame.draw.rect(self.screen, (30, 35, 40), (x, y, width, height), border_radius=6)
        
        # Fill with gradient (green to yellow to red)
        max_torque = 400.0
        fill_width = (torque / max_torque) * width
        
        # Draw gradient rectangles
        for i in range(int(fill_width)):
            ratio = i / width
            if ratio < 0.5:
                r = int(100 + ratio * 2 * 155)
                g = 200
                b = 50
            else:
                r = 255
                g = int(200 - (ratio - 0.5) * 2 * 150)
                b = 50
            pygame.draw.line(self.screen, (r, g, b), (x + i, y), (x + i, y + height))
        
        # Border
        pygame.draw.rect(self.screen, (255, 255, 255), (x, y, width, height), 3, border_radius=6)
        
        # Label
        label = self.font.render(f"ENGINE TORQUE: {torque:.0f} N·m", True, (255, 255, 255))
        self.screen.blit(label, (x, y - 35))
    
    def _draw_wheel_speed(self, wheel_speed_kmh, x, y, width, height):
        """Wheel speed bar"""
        # Background
        pygame.draw.rect(self.screen, (30, 35, 40), (x, y, width, height), border_radius=6)
        
        # Fill
        max_display = 350.0
        fill_width = (min(wheel_speed_kmh, max_display) / max_display) * width
        pygame.draw.rect(self.screen, (150, 100, 255), (x, y, fill_width, height))
        
        # Border
        pygame.draw.rect(self.screen, (255, 255, 255), (x, y, width, height), 3, border_radius=6)
        
        # Label
        label = self.font.render(f"WHEEL SPEED: {wheel_speed_kmh:.0f} km/h", True, (255, 255, 255))
        self.screen.blit(label, (x, y - 35))
    
    def _draw_info_panel(self, plant, controller, tick, time, x, y):
        """Bottom info panel with stats"""
        info = [
            f"Tick: {tick}  |  Time: {time:.2f}s  |  ",
            f"Torque Cuts: {controller.torque_cuts}  |  ",
            f"Mode Switches: {controller.mode_switches}  |  ",
            f"Road μ: {plant.mu:.2f}"
        ]
        text = "".join(info)
        rendered = self.font_small.render(text, True, (200, 200, 200))
        self.screen.blit(rendered, (x, y))
    
    def _spawn_particles(self, cx, cy):
        """Spawn particles for visual effect when slipping"""
        for _ in range(3):
            angle = random.uniform(0, 2 * math.pi)
            speed = random.uniform(2, 5)
            self.particles.append({
                'x': cx,
                'y': cy,
                'vx': math.cos(angle) * speed,
                'vy': math.sin(angle) * speed,
                'life': 30
            })
    
    def _update_particles(self):
        """Update and draw particle effects"""
        for p in self.particles[:]:
            p['x'] += p['vx']
            p['y'] += p['vy']
            p['life'] -= 1
            
            if p['life'] <= 0:
                self.particles.remove(p)
            else:
                alpha = int((p['life'] / 30) * 255)
                size = max(1, p['life'] // 10)
                color = (255, 100, 100, alpha)
                surf = pygame.Surface((size * 2, size * 2), pygame.SRCALPHA)
                pygame.draw.circle(surf, color, (size, size), size)
                self.screen.blit(surf, (int(p['x']) - size, int(p['y']) - size))
    
    def _draw_control_panel(self, x, y, controller):
        """Draw interactive control panel with mode buttons and reset"""
        panel_width = 340
        panel_height = 250
        
        # Panel background
        pygame.draw.rect(self.screen, (30, 35, 45), (x, y, panel_width, panel_height), border_radius=10)
        pygame.draw.rect(self.screen, (70, 80, 100), (x, y, panel_width, panel_height), 2, border_radius=10)
        
        # Panel title
        title = self.font.render("CONTROL PANEL", True, (200, 200, 200))
        title_rect = title.get_rect(center=(x + panel_width // 2, y + 20))
        self.screen.blit(title, title_rect)
        
        # Mode selection buttons
        modes = ["LAUNCH", "RACE", "WET"]
        mode_colors = {
            "LAUNCH": (0, 200, 100),
            "RACE": (60, 140, 255),
            "WET": (255, 180, 30),
        }
        
        btn_width = 95
        btn_height = 40
        btn_y = y + 50
        btn_spacing = 10
        start_x = x + (panel_width - (btn_width * 3 + btn_spacing * 2)) // 2
        
        for i, mode in enumerate(modes):
            btn_x = start_x + i * (btn_width + btn_spacing)
            btn_rect = pygame.Rect(btn_x, btn_y, btn_width, btn_height)
            self.mode_buttons[mode] = btn_rect
            
            # Highlight current mode
            if controller.mode == mode:
                pygame.draw.rect(self.screen, mode_colors[mode], btn_rect, border_radius=6)
                text_color = (0, 0, 0)
            else:
                pygame.draw.rect(self.screen, (50, 55, 65), btn_rect, border_radius=6)
                pygame.draw.rect(self.screen, mode_colors[mode], btn_rect, 2, border_radius=6)
                text_color = mode_colors[mode]
            
            # Mode text
            mode_text = self.font_small.render(mode, True, text_color)
            mode_rect = mode_text.get_rect(center=(btn_x + btn_width // 2, btn_y + btn_height // 2))
            self.screen.blit(mode_text, mode_rect)
            
            # Keyboard shortcut hint
            key_text = self.font_small.render(f"[{i+1}]", True, (120, 120, 120))
            key_rect = key_text.get_rect(center=(btn_x + btn_width // 2, btn_y + btn_height + 12))
            self.screen.blit(key_text, key_rect)
        
        # TC Toggle Button
        tc_y = y + 120
        tc_width = 150
        tc_height = 45
        tc_x = x + (panel_width - tc_width) // 2
        self.tc_button_rect = pygame.Rect(tc_x, tc_y, tc_width, tc_height)
        
        if self.traction_control_enabled:
            tc_color = (0, 180, 80)
            tc_text = "TC: ON"
        else:
            tc_color = (180, 60, 60)
            tc_text = "TC: OFF"
        
        pygame.draw.rect(self.screen, tc_color, self.tc_button_rect, border_radius=8)
        pygame.draw.rect(self.screen, (255, 255, 255), self.tc_button_rect, 2, border_radius=8)
        
        tc_label = self.font.render(tc_text, True, (255, 255, 255))
        tc_label_rect = tc_label.get_rect(center=(tc_x + tc_width // 2, tc_y + tc_height // 2))
        self.screen.blit(tc_label, tc_label_rect)
        
        # TC key hint
        tc_hint = self.font_small.render("[T] Toggle", True, (150, 150, 150))
        tc_hint_rect = tc_hint.get_rect(center=(tc_x + tc_width // 2, tc_y + tc_height + 14))
        self.screen.blit(tc_hint, tc_hint_rect)
        
        # Reset Button
        reset_y = y + 195
        reset_width = 120
        reset_height = 40
        reset_x = x + (panel_width - reset_width) // 2
        self.reset_button_rect = pygame.Rect(reset_x, reset_y, reset_width, reset_height)
        
        pygame.draw.rect(self.screen, (80, 80, 100), self.reset_button_rect, border_radius=6)
        pygame.draw.rect(self.screen, (150, 150, 170), self.reset_button_rect, 2, border_radius=6)
        
        reset_label = self.font.render("RESET", True, (200, 200, 200))
        reset_rect = reset_label.get_rect(center=(reset_x + reset_width // 2, reset_y + reset_height // 2))
        self.screen.blit(reset_label, reset_rect)
        
        # Reset key hint
        reset_hint = self.font_small.render("[R]", True, (120, 120, 120))
        reset_hint_rect = reset_hint.get_rect(center=(reset_x + reset_width // 2, reset_y + reset_height + 12))
        self.screen.blit(reset_hint, reset_hint_rect)
    
    def _draw_throttle_slider(self, x, y, width, height):
        """Draw vertical throttle slider"""
        # Store rect for click detection
        self.throttle_rect = pygame.Rect(x, y, width, height)
        
        # Background
        pygame.draw.rect(self.screen, (25, 30, 40), self.throttle_rect, border_radius=8)
        
        # Fill based on throttle position (from bottom up)
        fill_height = int(self.throttle_position * height)
        fill_rect = pygame.Rect(x, y + height - fill_height, width, fill_height)
        
        # Gradient fill color based on position
        if self.throttle_position > 0.7:
            fill_color = (255, 80, 80)  # Red at high throttle
        elif self.throttle_position > 0.4:
            fill_color = (255, 200, 50)  # Yellow at medium
        else:
            fill_color = (80, 200, 80)  # Green at low
        
        pygame.draw.rect(self.screen, fill_color, fill_rect, border_radius=8)
        
        # Border
        pygame.draw.rect(self.screen, (200, 200, 200), self.throttle_rect, 3, border_radius=8)
        
        # Slider knob position
        knob_y = y + height - fill_height
        knob_rect = pygame.Rect(x - 5, knob_y - 8, width + 10, 16)
        pygame.draw.rect(self.screen, (220, 220, 230), knob_rect, border_radius=4)
        pygame.draw.rect(self.screen, (100, 100, 110), knob_rect, 2, border_radius=4)
        
        # Labels
        title = self.font.render("THROTTLE", True, (200, 200, 200))
        title_rect = title.get_rect(center=(x + width // 2, y - 20))
        self.screen.blit(title, title_rect)
        
        # Percentage display
        pct_text = self.font_large.render(f"{int(self.throttle_position * 100)}%", True, (255, 255, 255))
        pct_rect = pct_text.get_rect(center=(x + width // 2, y + height + 25))
        self.screen.blit(pct_text, pct_rect)
        
        # Keyboard hints
        hint1 = self.font_small.render("[↑/↓]", True, (120, 120, 120))
        hint1_rect = hint1.get_rect(center=(x + width // 2, y + height + 50))
        self.screen.blit(hint1, hint1_rect)
        
        hint2 = self.font_small.render("[SPACE]", True, (120, 120, 120))
        hint2_rect = hint2.get_rect(center=(x + width // 2, y + height + 68))
        self.screen.blit(hint2, hint2_rect)
    
    def _draw_tc_status(self, x, y, width, height):
        """Draw traction control status indicator"""
        # Background
        if self.traction_control_enabled:
            bg_color = (20, 60, 40)
            border_color = (0, 180, 80)
            status = "ACTIVE"
        else:
            bg_color = (60, 30, 30)
            border_color = (200, 60, 60)
            status = "DISABLED"
        
        rect = pygame.Rect(x, y, width, height)
        pygame.draw.rect(self.screen, bg_color, rect, border_radius=6)
        pygame.draw.rect(self.screen, border_color, rect, 2, border_radius=6)
        
        # Status text
        label = self.font_small.render(f"TC: {status}", True, border_color)
        label_rect = label.get_rect(center=(x + width // 2, y + height // 2))
        self.screen.blit(label, label_rect)
    
    def _draw_help_text(self, x, y):
        """Draw keyboard shortcuts help at the bottom"""
        help_text = "Keys: [T] TC Toggle | [R] Reset | [1-3] Mode | [↑↓] Throttle | [SPACE] Full Throttle | [ESC] Quit"
        rendered = self.font_small.render(help_text, True, (120, 130, 140))
        self.screen.blit(rendered, (x, y))
    
    def get_user_inputs(self):
        """Return current user input state"""
        return {
            'throttle': self.throttle_position,
            'tc_enabled': self.traction_control_enabled,
            'user_throttle_active': self.user_throttle_active,
            'reset_requested': self.reset_requested,
            'mode_change': self.mode_change_requested
        }
    
    def clear_requests(self):
        """Clear one-time request flags after processing"""
        self.reset_requested = False
        self.mode_change_requested = None
    
    def close(self):
        pygame.quit()
