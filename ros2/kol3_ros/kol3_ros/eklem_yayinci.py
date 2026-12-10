"""3 servo açısını (parametre, derece) URDF'in 9 eklemine çevirip /joint_states'e yayınlar.
Açılar rqt_reconfigure'da kaydırıcı olarak görünür; ön kolun sınırı ana kola bağlı olduğu için
geçersiz duruşta yayın durur ve uyarı verilir.
"""
import os
import sys

import rclpy
from rcl_interfaces.msg import FloatingPointRange, ParameterDescriptor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

# kinematik_mk2.py RobotKolV3/pi'de: bu dosyanın gerçek yerinden (symlink çözülerek) 3 klasör yukarı, sonra pi
_BURASI = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.normpath(os.path.join(_BURASI, "..", "..", "..", "pi")))
import kinematik_mk2 as k  # noqa: E402


class EklemYayinci(Node):
    def __init__(self):
        super().__init__("eklem_yayinci")
        self._aci_parametresi("taban", 0.0, k.TABAN_ARALIK)
        self._aci_parametresi("ust", 90.0, k.UST_ARALIK)
        # tahrik = ön kolun tersi; ön kol sınırının en genişi (-90..30) + 180
        self._aci_parametresi("tahrik", 165.0, (90.0, 210.0))
        self.yayin = self.create_publisher(JointState, "joint_states", 10)
        self.create_timer(0.05, self.yayinla)

    def _aci_parametresi(self, ad, baslangic, aralik):
        """Derece cinsinden açı parametresi; aralığı olduğu için rqt'de kaydırıcı olarak görünür."""
        sinir = FloatingPointRange(from_value=float(aralik[0]), to_value=float(aralik[1]), step=0.0)
        self.declare_parameter(ad, baslangic, ParameterDescriptor(floating_point_range=[sinir]))

    def yayinla(self):
        taban, ust, tahrik = (self.get_parameter(ad).value for ad in ("taban", "ust", "tahrik"))
        if not k.aci_gecerli(ust, tahrik):
            lo, hi = k.on_kol_sinir(ust)
            self.get_logger().warn(f"sınır dışı: ana kol {ust:.0f}° iken tahrik {lo + 180:.0f}..{hi + 180:.0f}° olmalı",
                                   throttle_duration_sec=2.0)
            return
        m = JointState()
        m.header.stamp = self.get_clock().now().to_msg()
        m.name = k.URDF_EKLEMLER
        m.position = k.urdf_eklem_acilari(taban, ust, tahrik)
        self.yayin.publish(m)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        rclpy.spin(EklemYayinci())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
