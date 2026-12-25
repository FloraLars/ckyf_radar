#include <cassert>
#include "camera_calibration/calibration.hpp"
#include <QtWidgets>
#include <fstream>
#include <sstream>
#include <optional>

namespace calibration {
namespace {
class View final : public QGraphicsView {
 public:
  using QGraphicsView::QGraphicsView;
  std::function<void(QPointF)> add;
  std::function<void()> undo;
 protected:
  void mousePressEvent(QMouseEvent* e) override {
    auto p = mapToScene(e->pos());
    if (e->button()==Qt::RightButton) undo();
    else if (e->button()==Qt::LeftButton && sceneRect().contains(p)) add(p);
    else QGraphicsView::mousePressEvent(e);
  }
  void wheelEvent(QWheelEvent* e) override {
    double factor = e->angleDelta().y()>0 ? 1.25 : 0.8;
    if (transform().m11()*factor<12 && transform().m11()*factor>0.03) scale(factor,factor);
  }
};
}

bool open_dialog(QWidget* parent, const cv::Mat& rgb, const std::string& role,
                 const std::vector<double>& K, const std::vector<double>& distortion,
                 const std::string& points_path, const std::string& yaml_path) {
  assert(!rgb.empty() && rgb.type()==CV_8UC3);
  auto warn = [parent](const char* message) {
    QMessageBox::warning(parent,"标定失败",message);
    return false;
  };
  std::ifstream file(points_path);
  std::vector<cv::Point3d> points;
  std::string line;
  while (std::getline(file,line)) {
    std::istringstream row(line.substr(0,line.find('#')));
    row >> std::ws;
    if (row.eof()) continue;
    cv::Point3d p;
    if (!(row>>p.x>>p.y>>p.z)) return warn("关键点文件格式错误");
    points.push_back(p);
  }
  if (points.size()<4) return warn("关键点文件缺失或少于四行");
  QDialog dialog(parent);
  dialog.setWindowTitle(QString::fromStdString(role)+" 外参标定");
  dialog.resize(1150,760);
  QGraphicsScene scene;
  scene.setSceneRect(0,0,rgb.cols,rgb.rows);
  View view(&scene);
  view.setTransformationAnchor(QGraphicsView::AnchorUnderMouse);
  const QImage image(rgb.ptr(),rgb.cols,rgb.rows,int(rgb.step[0]),QImage::Format_RGB888);
  auto background = QPixmap::fromImage(image);
  QVBoxLayout layout(&dialog);
  QLabel tips("选择下一个场地点，左键标点，右键撤销，滚轮缩放，滚动条平移。绿色为选点，黄色为重投影。");
  layout.addWidget(&tips);
  layout.addWidget(&view,1);
  QLabel status;
  layout.addWidget(&status);
  QHBoxLayout controls;
  layout.addLayout(&controls);
  QComboBox next;
  QPushButton fit("适应窗口"), clear("清空"), run("计算外参"), apply("保存外参"), cancel("取消");
  QCheckBox sync("用已有相对位姿更新两台副相机");
  sync.setVisible(role=="main");
  controls.addWidget(&next);
  controls.addWidget(&fit);
  controls.addWidget(&clear);
  controls.addWidget(&run);
  controls.addWidget(&sync);
  controls.addWidget(&apply);
  controls.addWidget(&cancel);
  std::vector<int> selected;
  std::vector<cv::Point2d> pixels;
  std::optional<Result> result;
  auto marker = [&](QPointF at, QColor color, QString label) {
    auto item = scene.addEllipse(-4,-4,8,8,QPen(color,2));
    item->setPos(at);
    item->setFlag(QGraphicsItem::ItemIgnoresTransformations);
    auto text = new QGraphicsSimpleTextItem(label,item);
    text->setBrush(color);
    text->setPos(5,-17);
  };
  auto refresh = [&] {
    scene.clear();
    scene.addPixmap(background);
    next.clear();
    for (int i=0; i<int(points.size()); ++i) {
      auto p = points[i];
      if (std::find(selected.begin(),selected.end(),i)==selected.end())
        next.addItem(QString("%1: (%2, %3, %4) m").arg(i+1).arg(p.x).arg(p.y).arg(p.z),i);
    }
    for (size_t i=0; i<pixels.size(); ++i) {
      marker({pixels[i].x,pixels[i].y},Qt::green,QString::number(selected[i]+1));
      if (result) {
        auto q = result->projected[i];
        marker({q.x,q.y},Qt::yellow,{});
      }
    }
    run.setEnabled(pixels.size()>=4);
    apply.setEnabled(result.has_value());
    if (result) {
      auto center = -(result->pose.R.t()*result->pose.t);
      status.setText(QString("平均误差 %1 px，最大误差 %2 px，相机位置 (%3, %4, %5) m")
        .arg(result->mean_error,0,'f',2).arg(result->max_error,0,'f',2)
        .arg(center[0],0,'f',3).arg(center[1],0,'f',3).arg(center[2],0,'f',3));
    } else status.setText(QString("已选 %1 点，至少 4 点，建议 6 点或更多").arg(pixels.size()));
  };
  view.add = [&](QPointF p) {
    if (next.currentIndex()<0) return;
    selected.push_back(next.currentData().toInt());
    pixels.emplace_back(p.x(),p.y());
    result.reset();
    refresh();
  };
  view.undo = [&] {
    if (selected.empty()) return;
    int id = selected.back();
    selected.pop_back();
    pixels.pop_back();
    result.reset();
    refresh();
    next.setCurrentIndex(next.findData(id));
  };
  auto reset_view = [&] {view.fitInView(scene.sceneRect(),Qt::KeepAspectRatio);};
  QObject::connect(&fit,&QPushButton::clicked,reset_view);
  QObject::connect(&clear,&QPushButton::clicked,[&] {
    selected.clear(); pixels.clear(); result.reset(); refresh();
  });
  QObject::connect(&cancel,&QPushButton::clicked,&dialog,&QDialog::reject);
  QObject::connect(&run,&QPushButton::clicked,[&] {
    std::vector<cv::Point3d> world;
    for (int id : selected) world.push_back(points[id]);
    result = solve(world,pixels,K,distortion);
    if (!result->error.empty()) {
      QMessageBox::warning(&dialog,"标定失败",QString::fromStdString(result->error));
      result.reset();
    }
    refresh();
  });
  QObject::connect(&apply,&QPushButton::clicked,[&] {
    if (!result) return;
    std::ostringstream pose;
    pose << "R = " << result->pose.R << "\nt = " << result->pose.t;
    auto message = status.text()+"\n"+QString::fromStdString(pose.str())+
      "\n"+(sync.isChecked()?QString("将同时覆盖副相机外参，请确认相对位姿有效。\n"):QString())+
      "备份并更新相机配置文件？";
    if (QMessageBox::question(&dialog,"确认外参",message,QMessageBox::Yes|QMessageBox::No,
                              QMessageBox::No)!=QMessageBox::Yes) return;
    auto error = save(yaml_path,role,result->pose,sync.isChecked());
    if (error.empty()) dialog.accept();
    else QMessageBox::warning(&dialog,"写入失败",QString::fromStdString(error));
  });
  refresh();
  QTimer::singleShot(0,&dialog,reset_view);
  return dialog.exec()==QDialog::Accepted;
}
}  // namespace calibration
