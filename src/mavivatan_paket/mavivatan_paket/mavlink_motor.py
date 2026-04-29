import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist  # ROS 2'nin standart hareket mesajı
from pymavlink import mavutil


class MavlinkMotor(Node):
    def __init__(self):
        super().__init__('mavlink_motor_node')

        # Pixhawk bağlantısı (Jetson AGX Orin üzerinde genellikle /dev/ttyACM0 veya /dev/ttyTHS1 olur)
        self.bağlantı_portu = '/dev/ttyACM0'
        self.baud_rate = 115200

        try:
            self.master = mavutil.mavlink_connection(self.bağlantı_portu, baud=self.baud_rate)
            self.master.wait_heartbeat(timeout=3.0)
            self.get_logger().info("✅ Pixhawk ile MAVLink bağlantısı KURULDU!")
        except Exception as e:
            self.get_logger().warn(f"⚠️ Pixhawk bulunamadı. Simülasyon/Test modunda devam ediliyor: {e}")
            self.master = None

        # Otonom navigasyon algoritmasından (A*) gelecek standart hız komutlarını dinliyoruz
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10)

    def cmd_vel_callback(self, msg):
        # 1. Twist mesajından İleri (x) ve Dönüş (z) değerlerini alıyoruz
        ileri = msg.linear.x  # İleri/Geri hızı (-1.0 ile 1.0 arası)
        donus = msg.angular.z  # Sağa/Sola dönüş (-1.0 ile 1.0 arası)

        # 2. Diferansiyel İtki (Differential Thrust) Matematiği
        # Dümen olmadığı için dönüşleri motor hız farklarıyla sağlıyoruz
        sol_hiz_orani = ileri - donus
        sag_hiz_orani = ileri + donus

        # 3. Oranları VESC 6.7 için PWM sinyallerine çevirme
        # 1500 = Durma, 1100 = Tam Geri, 1900 = Tam İleri (400 birimlik genlik)
        sol_pwm = int(1500 + (sol_hiz_orani * 400))
        sag_pwm = int(1500 + (sag_hiz_orani * 400))

        # Motorların sınırları aşmasını ve zarar görmesini engellemek için güvenlik kilidi
        sol_pwm = max(1100, min(1900, sol_pwm))
        sag_pwm = max(1100, min(1900, sag_pwm))

        self.get_logger().info(f"Otonom Komut -> İskele (Sol): {sol_pwm} | Sancak (Sağ): {sag_pwm}")

        # 4. Pixhawk'a RC Override komutu gönderme
        # (Örnek konfigürasyon: Sol motor Kanal 1, Sağ motor Kanal 3'e bağlı kabul edilmiştir)
        if self.master:
            self.master.mav.rc_channels_override_send(
                self.master.target_system,
                self.master.target_component,
                sol_pwm, 0, sag_pwm, 0, 0, 0, 0, 0
            )


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkMotor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        # Sistem kapanırken veya acil durumda motorları durdur (PWM = 1500)
        if getattr(node, 'master', None):
            node.master.mav.rc_channels_override_send(
                node.master.target_system, node.master.target_component,
                1500, 0, 1500, 0, 0, 0, 0, 0)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()