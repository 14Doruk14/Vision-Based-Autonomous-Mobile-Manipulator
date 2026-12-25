// Robot Kol V3 adım 4j (B10) - YOLO çıkarım düğümü (C++, ONNX Runtime).
// /rover_kamera görüntüsü -> YOLO11n (kup, silindir) -> tespitler.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

constexpr int BOY = 640;   // modelin giriş boyu (dışa aktarırken imgsz=640)
const char * SINIFLAR[] = {"kup", "silindir"};

struct Tespit
{
  int sinif;        // 0 kup, 1 silindir
  float puan;
  cv::Rect2f kutu;  // orijinal görüntü pikseli (sol üst x, y, genişlik, yükseklik)
};

class YoloDugumu : public rclcpp::Node
{
public:
  YoloDugumu()
  : Node("yolo_dugumu"), ortam_(ORT_LOGGING_LEVEL_WARNING, "yolo")
  {
    auto model = declare_parameter("model", std::string(""));
    if (model.empty()) {
      throw std::runtime_error("model parametresi boş: -p model:=.../best.onnx");
    }
    esik_ = declare_parameter("esik", 0.25);       // ultralytics varsayılanı conf=0.25
    nms_esik_ = declare_parameter("nms_esik", 0.7); // ultralytics varsayılanı iou=0.7
    Ort::SessionOptions ayar;
    ayar.SetIntraOpNumThreads(declare_parameter("is_parcacigi", 4));
    oturum_ = std::make_unique<Ort::Session>(ortam_, model.c_str(), ayar);

    Ort::AllocatorWithDefaultOptions ayirici;
    auto giris = oturum_->GetInputNameAllocated(0, ayirici);
    auto cikis = oturum_->GetOutputNameAllocated(0, ayirici);
    auto sekil = oturum_->GetOutputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    RCLCPP_INFO(get_logger(), "model yüklendi: giriş '%s', çıkış '%s' %ldx%ldx%ld",
      giris.get(), cikis.get(), sekil[0], sekil[1], sekil[2]);
    yayinci_ = create_publisher<vision_msgs::msg::Detection2DArray>("yolo/tespitler", 10);
    abone_ = create_subscription<sensor_msgs::msg::Image>(
      "rover_kamera", rclcpp::QoS(1),
      [this](const sensor_msgs::msg::Image::ConstSharedPtr & m) { goruntu_geldi(m); });
  }

private:
  // Oranı bozmadan 640x640'a sığdır, boş kalan şeritleri griyle (114) doldur.
  cv::Mat letterbox(const cv::Mat & resim)
  {
    olcek_ = std::min(static_cast<double>(BOY) / resim.cols, static_cast<double>(BOY) / resim.rows);
    int w = static_cast<int>(std::round(resim.cols * olcek_));
    int h = static_cast<int>(std::round(resim.rows * olcek_));
    pay_x_ = (BOY - w) / 2;
    pay_y_ = (BOY - h) / 2;
    cv::Mat kare(BOY, BOY, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::Mat ic = kare(cv::Rect(pay_x_, pay_y_, w, h));   // karenin orta şeridi (kopya değil, aynı bellek)
    cv::resize(resim, ic, cv::Size(w, h));
    return kare;
  }

  void goruntu_geldi(const sensor_msgs::msg::Image::ConstSharedPtr & m)
  {
    auto bas = std::chrono::steady_clock::now();
    cv::Mat bgr = cv_bridge::toCvShare(m, "bgr8")->image;
    cv::Mat blob = cv::dnn::blobFromImage(letterbox(bgr), 1.0 / 255.0, cv::Size(), cv::Scalar(), true, false);

    std::array<int64_t, 4> sekil{1, 3, BOY, BOY};
    auto bellek = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value giris = Ort::Value::CreateTensor<float>(
      bellek, blob.ptr<float>(), blob.total(), sekil.data(), sekil.size());
    const char * giris_ad[] = {"images"};
    const char * cikis_ad[] = {"output0"};
    auto cikis = oturum_->Run(Ort::RunOptions{}, giris_ad, &giris, 1, cikis_ad, 1);
    int n = static_cast<int>(cikis[0].GetTensorTypeAndShapeInfo().GetShape()[2]);   // 8400
    auto tespitler = coz(cikis[0].GetTensorData<float>(), n);
    yayinla(tespitler, m->header);

    double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - bas).count();
    std::string ozet;
    for (const auto & t : tespitler) {
      char satir[96];
      std::snprintf(satir, sizeof(satir), " | %s %.2f (%.0f,%.0f) %.0fx%.0f", SINIFLAR[t.sinif], t.puan,
        t.kutu.x + t.kutu.width / 2, t.kutu.y + t.kutu.height / 2, t.kutu.width, t.kutu.height);
      ozet += satir;
    }
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%.1f ms, %zu tespit%s",
      ms, tespitler.size(), ozet.c_str());
  }

  // Tespitleri standart ROS mesajına koy: her biri kutu (piksel) + sınıf adı + puan.
  void yayinla(const std::vector<Tespit> & tespitler, const std_msgs::msg::Header & baslik)
  {
    vision_msgs::msg::Detection2DArray mesaj;
    mesaj.header = baslik;   // kameranın zaman damgası: tespit hangi kareden geldi
    for (const auto & t : tespitler) {
      vision_msgs::msg::Detection2D d;
      d.header = baslik;
      d.bbox.center.position.x = t.kutu.x + t.kutu.width / 2;
      d.bbox.center.position.y = t.kutu.y + t.kutu.height / 2;
      d.bbox.size_x = t.kutu.width;
      d.bbox.size_y = t.kutu.height;
      vision_msgs::msg::ObjectHypothesisWithPose h;
      h.hypothesis.class_id = SINIFLAR[t.sinif];
      h.hypothesis.score = t.puan;
      d.results.push_back(h);
      mesaj.detections.push_back(d);
    }
    yayinci_->publish(mesaj);
  }

  // Çıkış 1x6x8400: satır satır cx, cy, w, h, kup puanı, silindir puanı (model pikseli).
  std::vector<Tespit> coz(const float * p, int n)
  {
    std::vector<Tespit> adaylar;
    std::vector<cv::Rect> nms_kutulari;
    std::vector<float> puanlar;
    for (int i = 0; i < n; ++i) {
      float kup = p[4 * n + i], sil = p[5 * n + i];
      float puan = std::max(kup, sil);
      if (puan < esik_) {continue;}
      int sinif = kup >= sil ? 0 : 1;
      float w = p[2 * n + i] / olcek_, h = p[3 * n + i] / olcek_;
      float x = (p[i] - pay_x_) / olcek_ - w / 2, y = (p[n + i] - pay_y_) / olcek_ - h / 2;
      adaylar.push_back({sinif, puan, cv::Rect2f(x, y, w, h)});
      // sınıf başına NMS: silindir kutularını 10000 px sağa kaydır, küplerle hiç çakışmasınlar
      nms_kutulari.emplace_back(static_cast<int>(x) + sinif * 10000, static_cast<int>(y),
        static_cast<int>(w), static_cast<int>(h));
      puanlar.push_back(puan);
    }
    std::vector<int> kalan;
    cv::dnn::NMSBoxes(nms_kutulari, puanlar, esik_, nms_esik_, kalan);
    std::vector<Tespit> sonuc;
    for (int k : kalan) {sonuc.push_back(adaylar[k]);}
    return sonuc;
  }

  Ort::Env ortam_;
  std::unique_ptr<Ort::Session> oturum_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr yayinci_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr abone_;
  double olcek_ = 1.0;   // orijinal piksel * olcek_ + pay = model pikseli
  int pay_x_ = 0, pay_y_ = 0;
  float esik_, nms_esik_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<YoloDugumu>());
  rclcpp::shutdown();
  return 0;
}