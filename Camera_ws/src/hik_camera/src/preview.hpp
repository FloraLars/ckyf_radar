#pragma once

#include "pipeline_types.hpp"
#include "armor_detector.hpp"
#include <QPainter>
#include <QWidget>

class Preview : public QWidget {
 public:
  std::shared_ptr<const cv::Mat> current_image() const { return image_; }
  void set_fusion(QString text) {
    fusion_ = std::move(text);
    update();
  }
  void set_image(std::shared_ptr<const cv::Mat> image, std::vector<radar::Box> boxes = {},
                 std::vector<int> ids = {},
                 std::vector<std::optional<radar::Armor>> identities = {},
                 std::vector<std::optional<cv::Point3d>> positions = {}) {
    positions_ = std::move(positions);
    image_ = std::move(image);
    identities_ = std::move(identities);
    ids_ = std::move(ids);
    boxes_ = std::move(boxes);
    update();
  }

 protected:
  void paintEvent(QPaintEvent*) override {
    QPainter painter(this);
    painter.fillRect(rect(), Qt::black);
    if (!image_) {
      painter.setPen(Qt::white);
      painter.drawText(rect(), Qt::AlignCenter, "Waiting for camera...");
      return;
    }
    // The shared frame owns the pixels for the duration of painting.
    QImage rgb(image_->ptr(), image_->cols, image_->rows,
               static_cast<int>(image_->step[0]), QImage::Format_RGB888);
    QRect target(QPoint(), rgb.size().scaled(size(), Qt::KeepAspectRatio));
    target.moveCenter(rect().center());
    painter.drawImage(target, rgb);
    if (!fusion_.isEmpty()) {
      painter.setPen(Qt::cyan);
      painter.drawText(target.adjusted(8,8,-8,-8), Qt::AlignLeft | Qt::AlignTop, fusion_);
    }
    painter.translate(target.topLeft());
    const double sx = double(target.width()) / rgb.width();
    const double sy = double(target.height()) / rgb.height();
    QPen pen(Qt::green, 2);
    pen.setCosmetic(true);
    painter.setPen(pen);
    for (size_t i = 0; i < boxes_.size(); ++i) {
      if (!ids_.empty() && ids_[i] < 0) continue;
      const auto& b = boxes_[i];
      QRectF rect(b.x1*sx, b.y1*sy, (b.x2-b.x1)*sx, (b.y2-b.y1)*sy);
      painter.drawRect(rect);
      QString text;
      if (!ids_.empty()) text = QString("T%1 ").arg(ids_[i]);
      if (i < identities_.size() && identities_[i]) {
        const auto& plate = *identities_[i];
        const auto& r = plate.rect;
        painter.setPen(QPen(Qt::yellow, 2));
        painter.drawRect(QRectF(r.x*sx, r.y*sy, r.width*sx, r.height*sy));
        painter.setPen(pen);
        text += QString::fromStdString(plate.label());
      }
      if (i < positions_.size() && positions_[i]) {
        const auto& point = *positions_[i];
        text += QString(" (%1, %2) m").arg(point.x,0,'f',2).arg(point.y,0,'f',2);
        painter.drawEllipse(QPointF(rect.center().x(),rect.bottom()),3,3);
      }
      painter.drawText(rect.topLeft() + QPointF(2, 16), text);
    }
  }

 private:
  QString fusion_;
  std::vector<radar::Box> boxes_;
  std::vector<int> ids_;
  std::vector<std::optional<cv::Point3d>> positions_;
  std::vector<std::optional<radar::Armor>> identities_;
  std::shared_ptr<const cv::Mat> image_;
};
