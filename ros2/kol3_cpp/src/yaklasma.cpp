// Robot Kol V3 adım 4c - yaklaşma düğümü: görülen nesneyi kolun yerden alma bandına getirir.
// /hedef (rover'a göre nesne yeri, metre) -> /cmd_vel. Önce dönerek nesneyi karşıya al, sonra ilerle, bantta dur.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/bool.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class Yaklasma : public rclcpp::Node
{
public:
  Yaklasma() : Node("yaklasma")
  {
    hedef_mesafe_ = declare_parameter("hedef_mesafe_mm", 263.0);   // bandın ortası (232-295)
    tolerans_ = declare_parameter("tolerans_mm", 10.0);
    aci_tolerans_ = declare_parameter("aci_tolerans_derece", 3.0) * M_PI / 180.0;
    hiz_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    abone_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "hedef", 10, [this](const geometry_msgs::msg::PointStamped & m) {
        x_ = m.point.x * 1000.0;                   // metre -> mm
        y_ = m.point.y * 1000.0;
        son_gorulme_ = now();
        goruldu_ = true;
      });
    mesgul_abone_ = create_subscription<std_msgs::msg::Bool>(
      "kol_mesgul", 10, [this](const std_msgs::msg::Bool & m) { mesgul_ = m.data; });
    zamanlayici_ = create_wall_timer(50ms, [this]() { adim(); });   // 20 Hz kontrol döngüsü
  }

private:
  void adim()
  {
    geometry_msgs::msg::Twist komut;               // tüm hızlar 0 ile başlar
    if (mesgul_) {                                 // kol çalışıyor: ne ara ne yanaş, dur
      hiz_->publish(komut);                        // komut hâlâ sıfır
      return;
    }
    if (!goruldu_ || (now() - son_gorulme_).seconds() > 0.5) {
      komut.angular.z = 0.3;                       // hedef yok: yerinde dönerek ara
      hiz_->publish(komut);
      return;
    }
    const double aci = std::atan2(y_, x_);         // nesne ne kadar yanda (radyan, sol +)
    const double fark = std::hypot(x_, y_) - hedef_mesafe_;   // banda ne kadar uzak (mm)
    if (std::abs(fark) < tolerans_ && std::abs(aci) < aci_tolerans_) {
      if (!vardi_) {
        RCLCPP_INFO(get_logger(), "VARDI: mesafe %.0f mm, aci %.1f derece",
          fark + hedef_mesafe_, aci * 180.0 / M_PI);
        vardi_ = true;
      }
      hiz_->publish(komut);                        // sıfır hız = dur
      return;
    }
    vardi_ = false;
    komut.angular.z = std::clamp(1.5 * aci, -0.6, 0.6);            // P denetleyici: dönüş
    if (std::abs(aci) < 15.0 * M_PI / 180.0) {                     // önce yönel, sonra ilerle
      komut.linear.x = std::clamp(0.001 * fark, -0.08, 0.08);      // P denetleyici: ileri/geri (m/s)
    }
    hiz_->publish(komut);
  }

  double hedef_mesafe_, tolerans_, aci_tolerans_;
  double x_ = 0.0, y_ = 0.0;
  bool goruldu_ = false, vardi_ = false;
  rclcpp::Time son_gorulme_;
  bool mesgul_ = false;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr hiz_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr abone_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr mesgul_abone_;
  rclcpp::TimerBase::SharedPtr zamanlayici_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Yaklasma>());
  rclcpp::shutdown();
  return 0;
}