import colorsys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from pinkylib import LED 

from pinky_interfaces.srv import SetLed, SetBrightness

class LedServiceServer(Node):
    def __init__(self):
        super().__init__('led_service_server')
        
        self.led = LED()
        self.last_message = None

        # 'rainbow': 다른 명령이 올 때까지 타이머로 무지개를 돌림
        self.num_leds = self.declare_parameter('num_leds', 8).value
        self.rainbow_period = self.declare_parameter('rainbow_period', 3.0).value   # 한 바퀴 (초)
        self.rainbow_dt = 0.1
        self.rainbow_phase = 0.0
        self.rainbow_timer = self.create_timer(self.rainbow_dt, self.on_rainbow_timer, autostart=False)

        # 'blink': 다른 명령이 올 때까지 같은 색을 blink_dt 초 켜고 blink_dt 초 끔
        self.blink_color = None
        self.blink_on = False
        self.blink_timer = self.create_timer(
            self.declare_parameter('blink_dt', 0.5).value, self.on_blink_timer, autostart=False)

        self.led_service = self.create_service(SetLed, 'set_led', self.set_led_callback)
        self.brightness_service = self.create_service(SetBrightness, 'set_brightness', self.set_brightness_callback)
        self.get_logger().info('LED control service server is ready.')

    def rainbow_step(self):
        try:
            for i in range(self.num_leds):
                r, g, b = colorsys.hsv_to_rgb((self.rainbow_phase + i / self.num_leds) % 1.0, 1.0, 1.0)
                self.led.set_pixel(i, (int(r * 255), int(g * 255), int(b * 255)))
            self.led.show()
        except Exception as e:
            self.rainbow_timer.cancel()
            self.get_logger().error(f"Rainbow stopped: {str(e)}")
            raise
        self.rainbow_phase = (self.rainbow_phase + self.rainbow_dt / self.rainbow_period) % 1.0

    def on_rainbow_timer(self):
        try:
            self.rainbow_step()
        except Exception:
            pass   # rainbow_step 이 기록하고 타이머를 멈춤

    def on_blink_timer(self):
        try:
            self.blink_on = not self.blink_on
            self.led.fill(self.blink_color if self.blink_on else (0, 0, 0))
        except Exception as e:
            self.blink_timer.cancel()
            self.get_logger().error(f"Blink stopped: {str(e)}")

    def set_led_callback(self, request, response):
        if self.led is None:
            response.success = False
            response.message = "LED object is not initialized."
            return response

        command = request.command.lower()
        color = (request.r, request.g, request.b)
        
        try:
            if command in ('set_pixel', 'fill', 'clear'):
                self.rainbow_timer.cancel()
                self.blink_timer.cancel()

            if command == 'set_pixel':
                for pixel in request.pixels:
                    self.led.set_pixel(pixel, color)
                
                self.led.show()
                response.success = True
                response.message = f"Set pixel(s) {request.pixels} to color {color}."
            
            elif command == 'fill':
                self.led.fill(color)
                response.success = True
                response.message = f"Filled all LEDs with color {color}."

            elif command == 'clear':
                self.led.clear()
                response.success = True
                response.message = "Cleared all LEDs."

            elif command == 'blink':
                self.rainbow_timer.cancel()
                if self.blink_timer.is_canceled() or color != self.blink_color:
                    self.led.fill(color)
                    self.blink_color, self.blink_on = color, True
                    self.blink_timer.reset()
                response.success = True
                response.message = f"Blinking color {color}."

            elif command == 'rainbow':
                self.blink_timer.cancel()
                if self.rainbow_timer.is_canceled():
                    self.rainbow_step()
                    self.rainbow_timer.reset()
                response.success = True
                response.message = "Rainbow running."
            
            else:
                response.success = False
                response.message = f"Failed: Unknown command. Available commands: 'set_pixel', 'fill', 'clear', 'blink', 'rainbow'."

            if response.message != self.last_message:   # 같은 명령이 되풀이되면 한 번만 기록
                self.get_logger().info(response.message)
                self.last_message = response.message

        except IndexError as e:
            response.success = False
            response.message = f"Failed: {str(e)}"
            self.get_logger().error(response.message)
        except Exception as e:
            response.success = False
            response.message = f"Failed: Error during LED control - {str(e)}"
            self.get_logger().error(response.message)

        return response
   
    def set_brightness_callback(self, request, response):
        if self.led is None:
            response.success = False
            response.message = "LED object is not initialized."
            return response

        try:
            self.led.set_brightness(request.brightness)
            response.success = True
            response.message = f"Set LED brightness to {request.brightness}."
            self.get_logger().info(response.message)
        
        except (ValueError, Exception) as e:
            response.success = False
            response.message = f"Failed: Error during brightness control - {str(e)}"
            self.get_logger().error(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    led_service_node = LedServiceServer()
    try:
        rclpy.spin(led_service_node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        led_service_node.led.clear()
        led_service_node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()