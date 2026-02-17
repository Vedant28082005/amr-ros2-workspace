import rclpy
from rclpy.node import Node
from gpiozero import RotaryEncoder
import time

class EncoderTest(Node):
    def __init__(self):
        super().__init__('encoder_test_node')
        # Pins from your hardware setup
        self.l_encoder = RotaryEncoder(17, 27, max_steps=0)
        self.r_encoder = RotaryEncoder(22, 10, max_steps=0)
        
        self.create_timer(0.1, self.log_encoders)
        self.get_logger().info("Encoder Test Started. Spin wheels FORWARD manually.")

    def log_encoders(self):
        # We want to see both numbers increasing when moving forward
        print(f"Left: {self.l_encoder.steps} | Right: {self.r_encoder.steps}", end='\r')

def main():
    rclpy.init()
    node = EncoderTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()

if __name__ == '__main__':
    main()

