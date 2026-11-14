#include <QApplication>
#include <QCloseEvent>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPaintEvent>
#include <QPointF>
#include <QPixmap>
#include <QPen>
#include <QProcess>
#include <QPushButton>
#include <QRectF>
#include <QScrollArea>
#include <QSizePolicy>
#include <QSplitter>
#include <QStringList>
#include <QTextCursor>
#include <QTextEdit>
#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <signal.h>

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

namespace {

const QString kBackground = QStringLiteral("#1e1e1e");
const QString kCard = QStringLiteral("#2b2b2b");
const QString kText = QStringLiteral("#e6e6e6");
const QString kMuted = QStringLiteral("#9a9a9a");
const QString kBlue = QStringLiteral("#388bfd");
const QString kGreen = QStringLiteral("#3fb950");
const QString kRed = QStringLiteral("#f85149");
constexpr double kPi = 3.14159265358979323846;

QString shellQuote(const QString &value) {
  QString escaped = value;
  escaped.replace(QLatin1Char('\''), QStringLiteral("'\\''"));
  return QStringLiteral("'") + escaped + QStringLiteral("'");
}

struct Service {
  QString id;
  QString title;
  QString description;
  QString command;
  QString workingDirectory;
  bool confirmation{false};
  std::unique_ptr<QProcess> process;
  QLabel *status{nullptr};
  QPushButton *startButton{nullptr};
  QPushButton *stopButton{nullptr};
};

struct Telemetry {
  bool haveGps{false};
  double latitude{0.0};
  double longitude{0.0};
  double altitude{0.0};
  double heading{-1.0};
  QString navState{QStringLiteral("ROS verisi bekleniyor")};
  QString safetyState{QStringLiteral("VERI_YOK")};
  bool safetyStop{true};
  std::vector<QPointF> stableRoute;
  std::vector<QPointF> escapeRoute;
};

class RouteMap final : public QWidget {
 public:
  explicit RouteMap(QWidget *parent = nullptr) : QWidget(parent) {
    setMinimumHeight(300);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  }

  void setRoute(const std::vector<QPointF> &route) {
    route_ = route;
    update();
  }

  void setTelemetry(const Telemetry &telemetry) {
    telemetry_ = telemetry;
    update();
  }

 protected:
  void paintEvent(QPaintEvent *) override {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.fillRect(rect(), QColor(QStringLiteral("#15191e")));

    std::vector<QPointF> bounds = route_;
    bounds.insert(bounds.end(), telemetry_.stableRoute.begin(),
                  telemetry_.stableRoute.end());
    bounds.insert(bounds.end(), telemetry_.escapeRoute.begin(),
                  telemetry_.escapeRoute.end());
    if (telemetry_.haveGps) {
      bounds.emplace_back(telemetry_.latitude, telemetry_.longitude);
    }
    if (bounds.empty()) {
      painter.setPen(QColor(kMuted));
      painter.drawText(rect(), Qt::AlignCenter,
                       QStringLiteral("Rota verisi bulunamadı"));
      return;
    }

    double minLat = bounds.front().x(), maxLat = bounds.front().x();
    double minLon = bounds.front().y(), maxLon = bounds.front().y();
    for (const auto &point : bounds) {
      minLat = std::min(minLat, point.x());
      maxLat = std::max(maxLat, point.x());
      minLon = std::min(minLon, point.y());
      maxLon = std::max(maxLon, point.y());
    }
    const double centerLat = (minLat + maxLat) * 0.5;
    const double longitudeScale = std::max(0.01, std::cos(centerLat * kPi / 180.0));
    const double spanX = std::max((maxLon - minLon) * longitudeScale, 1.0e-7);
    const double spanY = std::max(maxLat - minLat, 1.0e-7);
    const QRectF area = QRectF(rect()).adjusted(24.0, 24.0, -24.0, -24.0);
    const double scale = std::min(area.width() / spanX, area.height() / spanY);
    const QPointF offset((width() - spanX * scale) * 0.5,
                         (height() - spanY * scale) * 0.5);
    const auto project = [&](const QPointF &point) {
      return QPointF(offset.x() + (point.y() - minLon) * longitudeScale * scale,
                     offset.y() + (maxLat - point.x()) * scale);
    };
    const auto drawRoute = [&](const std::vector<QPointF> &points,
                               const QColor &color, Qt::PenStyle style) {
      if (points.size() < 2) return;
      QPainterPath path;
      path.moveTo(project(points.front()));
      for (std::size_t i = 1; i < points.size(); ++i) {
        path.lineTo(project(points[i]));
      }
      QPen pen(color, 3.0, style, Qt::RoundCap, Qt::RoundJoin);
      painter.setPen(pen);
      painter.drawPath(path);
    };

    drawRoute(route_, QColor(kBlue), Qt::SolidLine);
    drawRoute(telemetry_.stableRoute, QColor(kGreen), Qt::DashLine);
    drawRoute(telemetry_.escapeRoute, QColor(QStringLiteral("#d29922")),
              Qt::SolidLine);

    if (telemetry_.haveGps) {
      const QPointF vehicle = project(
          QPointF(telemetry_.latitude, telemetry_.longitude));
      painter.setPen(Qt::NoPen);
      painter.setBrush(QColor(kRed));
      painter.drawEllipse(vehicle, 7.0, 7.0);
      if (telemetry_.heading >= 0.0) {
        const double angle = telemetry_.heading * kPi / 180.0;
        const QPointF tip(vehicle.x() + 18.0 * std::sin(angle),
                         vehicle.y() - 18.0 * std::cos(angle));
        painter.setPen(QPen(QColor(kRed), 3.0, Qt::SolidLine,
                            Qt::RoundCap));
        painter.drawLine(vehicle, tip);
      }
    }
  }

 private:
  std::vector<QPointF> route_;
  Telemetry telemetry_;
};

class OperatorWindow final : public QMainWindow {
 public:
  OperatorWindow() {
    const QByteArray root = qgetenv("OGACA_ROOT");
    projectRoot_ = root.isEmpty() ? QDir::currentPath() : QString::fromLocal8Bit(root);
    setWindowTitle(QStringLiteral("OGACA · Araç Kontrol Merkezi"));
    resize(1440, 900);
    setMinimumSize(720, 600);
    setStyleSheet(QStringLiteral(
        "QMainWindow, QWidget { background: %1; color: %2; }"
        "QFrame#card { background: %3; border-radius: 5px; }"
        "QPushButton { background: #333333; border: 0; padding: 7px 10px; "
        "border-radius: 3px; color: %2; }"
        "QPushButton:hover { background: #3a4a5a; }"
        "QPushButton:disabled { color: #777777; }"
        "QTextEdit { background: #0d0d0d; color: %2; border: 0; "
        "font-family: monospace; }")
        .arg(kBackground, kText, kCard));

    buildServices();
    buildInterface();
    selectedRoute_ = QDir(projectRoot_).filePath("navigation/gebze.csv");
    gpsRoute_ = QDir(projectRoot_).filePath("navigation/gps_log.csv");
    loadRoute(selectedRoute_);
    if (Service *telemetryService = serviceById("operator_telemetry")) {
      startService(*telemetryService);
    }
    auto *timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this] {
      refreshTelemetry();
      refreshCameras();
      refreshServiceStates();
    });
    timer->start(300);
    refreshTelemetry();
  }

 protected:
  void closeEvent(QCloseEvent *event) override {
    const bool running = std::any_of(
        services_.begin(), services_.end(), [](const auto &service) {
          return service->process &&
                 service->process->state() != QProcess::NotRunning;
        });
    if (running) {
      const auto answer = QMessageBox::question(
          this, QStringLiteral("OGACA'yı kapat"),
          QStringLiteral("Çalışan servisler durdurulsun mu?"),
          QMessageBox::Yes | QMessageBox::No, QMessageBox::Yes);
      if (answer != QMessageBox::Yes) {
        event->ignore();
        return;
      }
      stopAllServicesAndWait();
    }
    event->accept();
  }

 private:
  QString projectRoot_;
  QString selectedRoute_;
  QString gpsRoute_;
  std::vector<std::unique_ptr<Service>> services_;
  RouteMap *map_{nullptr};
  QLabel *gpsValue_{nullptr};
  QLabel *navValue_{nullptr};
  QLabel *safetyValue_{nullptr};
  QLabel *logTitle_{nullptr};
  QTextEdit *console_{nullptr};
  std::vector<std::pair<QString, QLabel *>> cameraPanels_;
  Telemetry telemetry_;

  void buildServices() {
    const auto add = [this](const QString &id, const QString &title,
                            const QString &description,
                            const QString &command,
                            const QString &workingDirectory,
                            bool confirmation = false) {
      auto service = std::make_unique<Service>();
      service->id = id;
      service->title = title;
      service->description = description;
      service->command = command;
      service->workingDirectory = workingDirectory;
      service->confirmation = confirmation;
      services_.push_back(std::move(service));
    };

    add("rslidar", "1. LiDAR sensörü",
        "RoboSense sürücüsünü ve nokta bulutunu başlatır.",
        "./rust/target/release/ogaca_lidar_launcher", ".");
    add("nav2", "2. Navigasyon ve engel haritası (Nav2)",
        "Navigasyon ve LiDAR tabanlı engel davranışını başlatır.",
        "ros2 launch nav2_dry_run nav2_dry_run.launch.py", ".");
    add("rviz", "3. Harita ekranı (RViz)",
        "Nav2 harita ve TF çerçevelerini görüntüler.",
        "ros2 run rviz2 rviz2 --ros-args -r /tf:=/nav2_gps/tf -r /tf_static:=/nav2_gps/tf_static",
        ".");
    add("mavros", "Uçuş kontrolcüsü ve GPS",
        "GPS ve IMU verisini ROS 2'ye aktarır.",
        "ros2 launch mavros apm.launch fcu_url:=/dev/serial/by-id/usb-Hex_ProfiCNC_CubeBlack_22004D001551393435393230-if00",
        ".");
    add("gps", "GPS rota takibi",
        "Araca sürüş komutu verebilir; güvenli test alanında kullanın.",
        "python3 main.py", "navigation", true);
    add("engel_zed", "Ön kamera · engel algılama",
        "ZED kameradan engel ve trafik öğelerini izler.",
        "../install/nav2_dry_run_cpp/lib/nav2_dry_run_cpp/zed_obstacle_observer",
        "navigation");
    add("serit_zed", "Şerit kamerası ve algılama",
        "Şerit kamerası görüntüsünü ve merkezleme verisini üretir.",
        "python3 serit_zed_gozlemci.py", "navigation");
    add("tabela_zed", "Trafik levhası algılama",
        "Kamera görüntüsündeki trafik levhalarını algılar.",
        "python3 zed_tabela.py", "traffic_sign_detection");
    add("operator_telemetry", "Telemetri köprüsü",
        "ROS konum, navigasyon ve güvenlik durumunu arayüze aktarır.",
        "ros2 run nav2_dry_run_cpp operator_telemetry_bridge", ".");
  }

  QWidget *makeCard(QWidget *parent = nullptr) {
    auto *card = new QFrame(parent);
    card->setObjectName(QStringLiteral("card"));
    return card;
  }

  void buildInterface() {
    auto *central = new QWidget(this);
    auto *outer = new QVBoxLayout(central);
    outer->setContentsMargins(14, 10, 14, 12);
    outer->setSpacing(7);

    auto *title = new QLabel(QStringLiteral("OGACA | Araç Kontrol Merkezi"));
    title->setStyleSheet(QStringLiteral("font-size: 19px; font-weight: bold;"));
    outer->addWidget(title);
    auto *hint = new QLabel(QStringLiteral(
        "Arayüz açılınca robot servisleri başlamaz. Servisleri gerektiğinde "
        "tek tek başlatın; GPS sürüşü ayrıca onay ister."));
    hint->setStyleSheet(QStringLiteral("color: %1;").arg(kMuted));
    outer->addWidget(hint);

    auto *splitter = new QSplitter(Qt::Horizontal);
    splitter->setChildrenCollapsible(false);
    splitter->addWidget(buildLeftPanel());
    splitter->addWidget(buildRightPanel());
    splitter->setSizes({650, 760});
    outer->addWidget(splitter, 1);
    setCentralWidget(central);
  }

  QWidget *buildLeftPanel() {
    auto *panel = new QWidget;
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(0, 0, 8, 0);
    auto *heading = new QLabel(QStringLiteral("Canlı harita ve araç durumu"));
    heading->setStyleSheet(QStringLiteral("color: %1; font-weight: bold;").arg(kBlue));
    layout->addWidget(heading);

    map_ = new RouteMap;
    layout->addWidget(map_, 1);

    auto *routeButtons = new QHBoxLayout;
    addRouteButton(routeButtons, QStringLiteral("GEBZE"), "gebze.csv");
    addRouteButton(routeButtons, QStringLiteral("ZONGULDAK"),
                   "rotalar/--rota--zongudak.csv");
    addRouteButton(routeButtons, QStringLiteral("KAYIT"), "gps_log.csv");
    layout->addLayout(routeButtons);

    auto *telemetryCard = makeCard(panel);
    auto *telemetryLayout = new QVBoxLayout(telemetryCard);
    telemetryLayout->setContentsMargins(10, 8, 10, 8);
    gpsValue_ = addTelemetryRow(telemetryLayout, QStringLiteral("Araç konumu"));
    addTelemetryRow(telemetryLayout, QStringLiteral("GPS doğruluğu"));
    addTelemetryRow(telemetryLayout, QStringLiteral("GPS / IMU frekansı"));
    navValue_ = addTelemetryRow(telemetryLayout, QStringLiteral("Navigasyon"));
    safetyValue_ = addTelemetryRow(telemetryLayout, QStringLiteral("LiDAR güvenliği"));
    layout->addWidget(telemetryCard);

    auto *cameraRow = new QHBoxLayout;
    addCameraPanel(cameraRow, QStringLiteral("Ön kamera · engel"),
                   "navigation/logs/engel_zed_goruntu.jpg");
    addCameraPanel(cameraRow, QStringLiteral("Şerit kamerası"),
                   "navigation/logs/serit_zed_goruntu.jpg");
    addCameraPanel(cameraRow, QStringLiteral("Tabela kamerası"),
                   "navigation/logs/tabela_zed_goruntu.jpg");
    layout->addLayout(cameraRow);
    return panel;
  }

  QWidget *buildRightPanel() {
    auto *scroll = new QScrollArea;
    scroll->setWidgetResizable(true);
    auto *panel = new QWidget;
    auto *layout = new QVBoxLayout(panel);
    layout->setContentsMargins(4, 0, 0, 0);
    addServiceGroup(layout, QStringLiteral("Ana sistem · sırayla başlat"),
                    {"rslidar", "nav2", "rviz"});
    addServiceGroup(layout, QStringLiteral("Ek servisler"),
                    {"mavros", "gps", "operator_telemetry"});
    addServiceGroup(layout, QStringLiteral("Görüntü işleme servisleri"),
                    {"engel_zed", "serit_zed", "tabela_zed"});

    auto *bar = new QHBoxLayout;
    logTitle_ = new QLabel(QStringLiteral("Çalışma günlüğü"));
    logTitle_->setStyleSheet(QStringLiteral("color: %1; font-weight: bold;").arg(kBlue));
    bar->addWidget(logTitle_);
    bar->addStretch();
    auto *allLogs = new QPushButton(QStringLiteral("Arayüz günlüğü"));
    connect(allLogs, &QPushButton::clicked, this, [this] {
      logTitle_->setText(QStringLiteral("Çalışma günlüğü · arayüz"));
      console_->clear();
      appendLog(QStringLiteral("Arayüz günlüğü seçildi."));
    });
    bar->addWidget(allLogs);
    auto *stopAll = new QPushButton(QStringLiteral("Tüm süreçleri durdur"));
    stopAll->setStyleSheet(QStringLiteral("background: %1; color: white;").arg(kRed));
    connect(stopAll, &QPushButton::clicked, this, [this] { stopAllServices(); });
    bar->addWidget(stopAll);
    layout->addLayout(bar);

    console_ = new QTextEdit;
    console_->setReadOnly(true);
    console_->setMinimumHeight(160);
    layout->addWidget(console_, 1);
    scroll->setWidget(panel);
    return scroll;
  }

  QLabel *addTelemetryRow(QVBoxLayout *layout, const QString &label) {
    auto *row = new QHBoxLayout;
    auto *name = new QLabel(label);
    name->setMinimumWidth(155);
    name->setStyleSheet(QStringLiteral("color: %1;").arg(kMuted));
    auto *value = new QLabel(QStringLiteral("-"));
    row->addWidget(name);
    row->addWidget(value, 1);
    layout->addLayout(row);
    return value;
  }

  void addRouteButton(QHBoxLayout *layout, const QString &label,
                      const QString &relativePath) {
    auto *button = new QPushButton(label);
    connect(button, &QPushButton::clicked, this, [this, relativePath] {
      selectedRoute_ = QDir(projectRoot_).filePath("navigation/" + relativePath);
      loadRoute(selectedRoute_);
      appendLog(QStringLiteral("Harita seçildi: %1").arg(relativePath));
    });
    layout->addWidget(button, 1);
  }

  void addCameraPanel(QHBoxLayout *layout, const QString &title,
                      const QString &relativePath) {
    auto *card = makeCard(this);
    auto *column = new QVBoxLayout(card);
    column->setContentsMargins(5, 5, 5, 5);
    auto *heading = new QLabel(title);
    heading->setStyleSheet(QStringLiteral("font-size: 11px; color: %1;").arg(kMuted));
    auto *image = new QLabel(QStringLiteral("Görüntü bekleniyor"));
    image->setAlignment(Qt::AlignCenter);
    image->setMinimumSize(110, 65);
    image->setStyleSheet(QStringLiteral("background: #15191e;"));
    column->addWidget(heading);
    column->addWidget(image, 1);
    layout->addWidget(card, 1);
    cameraPanels_.emplace_back(relativePath, image);
  }

  Service *serviceById(const QString &id) {
    for (auto &service : services_) {
      if (service->id == id) return service.get();
    }
    return nullptr;
  }

  void addServiceGroup(QVBoxLayout *layout, const QString &title,
                       const QStringList &serviceIds) {
    auto *heading = new QLabel(title);
    heading->setStyleSheet(QStringLiteral(
        "color: %1; font-weight: bold; margin-top: 6px;").arg(kBlue));
    layout->addWidget(heading);
    for (const auto &id : serviceIds) {
      Service *service = serviceById(id);
      if (service) addServiceRow(layout, *service);
    }
  }

  void addServiceRow(QVBoxLayout *layout, Service &service) {
    auto *card = makeCard(this);
    auto *row = new QHBoxLayout(card);
    row->setContentsMargins(8, 6, 8, 6);
    auto *description = new QVBoxLayout;
    auto *title = new QLabel(service.title);
    title->setStyleSheet(QStringLiteral("font-weight: bold;"));
    auto *details = new QLabel(service.description);
    details->setWordWrap(true);
    details->setStyleSheet(QStringLiteral("font-size: 11px; color: %1;").arg(kMuted));
    description->addWidget(title);
    description->addWidget(details);
    row->addLayout(description, 1);

    service.status = new QLabel(QStringLiteral("Kapalı"));
    service.status->setMinimumWidth(90);
    service.status->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    row->addWidget(service.status);
    service.startButton = new QPushButton(QStringLiteral("Başlat"));
    service.stopButton = new QPushButton(QStringLiteral("Durdur"));
    service.stopButton->setEnabled(false);
    row->addWidget(service.startButton);
    row->addWidget(service.stopButton);
    connect(service.startButton, &QPushButton::clicked, this,
            [this, &service] { startService(service); });
    connect(service.stopButton, &QPushButton::clicked, this,
            [this, &service] { stopService(service); });
    layout->addWidget(card);
  }

  void startService(Service &service) {
    if (service.process &&
        service.process->state() != QProcess::NotRunning) {
      return;
    }
    if (service.confirmation) {
      const auto answer = QMessageBox::warning(
          this, service.title,
          QStringLiteral("GPS rota takibi aracı hareket ettirebilir. "
                         "Seçili rota ve güvenli test alanını doğruladınız mı?"),
          QMessageBox::Yes | QMessageBox::Cancel, QMessageBox::Cancel);
      if (answer != QMessageBox::Yes) return;
    }
    if (service.id == "gps") {
      if (!QFileInfo(gpsRoute_).isFile()) {
        QMessageBox::warning(this, service.title,
                             QStringLiteral("Seçili GPS rotası bulunamadı:\n%1")
                                 .arg(gpsRoute_));
        return;
      }
    }

    auto process = std::make_unique<QProcess>();
    process->setProcessChannelMode(QProcess::MergedChannels);
    const QString workingDirectory =
        QDir(projectRoot_).filePath(service.workingDirectory);
    process->setWorkingDirectory(workingDirectory);
    const QString rosSetup = QStringLiteral(
        "source /opt/ros/jazzy/setup.bash && "
        "source %1/install/setup.bash && "
        "export ROS_DOMAIN_ID=0 && unset ROS_LOCALHOST_ONLY && "
        "export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST && ")
                                 .arg(shellQuote(projectRoot_));
    QString command = service.command;
    if (service.id == "gps") {
      command = QStringLiteral("export OGACA_ROUTE_CSV=%1 && %2")
                    .arg(shellQuote(gpsRoute_), command);
    }
    const QString script =
        QStringLiteral("export OGACA_ROOT=%1 && export PATH=%2/.venv/bin:$PATH && "
                       "%3 exec %4")
            .arg(shellQuote(projectRoot_), shellQuote(projectRoot_), rosSetup,
                 command);
    process->setProgram(QStringLiteral("setsid"));
    process->setArguments({QStringLiteral("bash"), QStringLiteral("-lc"), script});
    connect(process.get(), &QProcess::readyReadStandardOutput, this,
            [this, &service, processPtr = process.get()] {
              const QByteArray output = processPtr->readAllStandardOutput();
              if (!output.isEmpty()) appendServiceLog(service, output);
            });
    connect(process.get(), &QProcess::started, this, [this, &service] {
      setServiceState(service, QStringLiteral("ÇALIŞIYOR"), true);
      appendLog(QStringLiteral("BAŞLATILDI → %1").arg(service.title));
    });
    connect(process.get(),
            qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this,
            [this, &service](int exitCode, QProcess::ExitStatus status) {
              const QString message =
                  status == QProcess::NormalExit && exitCode == 0
                      ? QStringLiteral("Servis durdu.")
                      : QStringLiteral("Servis sonlandı (kod %1).").arg(exitCode);
              setServiceState(service, message, false);
            });
    connect(process.get(), &QProcess::errorOccurred, this,
            [this, &service](QProcess::ProcessError error) {
              if (error == QProcess::FailedToStart) {
                setServiceState(service,
                                QStringLiteral("Başlatılamadı: %1")
                                    .arg(service.process->errorString()),
                                false);
              }
            });
    service.process = std::move(process);
    service.process->start();
    setServiceState(service, QStringLiteral("Başlatılıyor"), true);
    logTitle_->setText(QStringLiteral("Çalışma günlüğü · %1").arg(service.title));
    appendLog(QStringLiteral("BAŞLATILIYOR → %1").arg(service.title));
  }

  void stopService(Service &service) {
    if (!service.process ||
        service.process->state() == QProcess::NotRunning) {
      return;
    }
    setServiceState(service, QStringLiteral("Durduruluyor"), true);
    const qint64 processGroup = service.process->processId();
    if (processGroup > 0) {
      ::kill(-static_cast<pid_t>(processGroup), SIGINT);
      QTimer::singleShot(2000, this, [this, &service, processGroup] {
        if (!service.process ||
            service.process->state() == QProcess::NotRunning) return;
        ::kill(-static_cast<pid_t>(processGroup), SIGTERM);
        QTimer::singleShot(1000, this, [this, &service, processGroup] {
          if (!service.process ||
              service.process->state() == QProcess::NotRunning) return;
          ::kill(-static_cast<pid_t>(processGroup), SIGKILL);
        });
      });
    } else {
      service.process->terminate();
    }
  }

  void stopAllServices() {
    for (auto &service : services_) stopService(*service);
  }

  void stopAllServicesAndWait() {
    for (auto &service : services_) {
      if (!service->process ||
          service->process->state() == QProcess::NotRunning) continue;
      const qint64 group = service->process->processId();
      if (group > 0) ::kill(-static_cast<pid_t>(group), SIGINT);
      if (!service->process->waitForFinished(2000)) {
        if (group > 0) ::kill(-static_cast<pid_t>(group), SIGTERM);
        if (!service->process->waitForFinished(1000)) {
          if (group > 0) ::kill(-static_cast<pid_t>(group), SIGKILL);
          service->process->waitForFinished(1000);
        }
      }
    }
  }

  void setServiceState(Service &service, const QString &text, bool running) {
    if (!service.status) return;
    service.status->setText(text);
    service.status->setStyleSheet(QStringLiteral("color: %1;")
                                      .arg(running ? kGreen : kMuted));
    service.startButton->setEnabled(!running);
    service.stopButton->setEnabled(running);
  }

  void appendServiceLog(const Service &service, const QByteArray &output) {
    const QString text = QString::fromLocal8Bit(output);
    const QString logPath =
        QDir(projectRoot_).filePath("operator_ui/loglar/" + service.id + ".log");
    QFile file(logPath);
    if (file.open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
      file.write(output);
    } else {
      appendLog(QStringLiteral("Günlük dosyasına yazılamadı: %1")
                    .arg(file.errorString()));
    }
    if (logTitle_ && logTitle_->text().endsWith(service.title)) {
      console_->moveCursor(QTextCursor::End);
      console_->insertPlainText(text);
      console_->moveCursor(QTextCursor::End);
    }
  }

  void appendLog(const QString &text) {
    if (!console_) return;
    console_->append(text);
  }

  void refreshServiceStates() {
    for (auto &service : services_) {
      if (!service->process ||
          service->process->state() != QProcess::NotRunning) continue;
      if (service->status &&
          (service->status->text() == QStringLiteral("Başlatılıyor") ||
           service->status->text() == QStringLiteral("Durduruluyor"))) {
        setServiceState(*service, QStringLiteral("Kapalı"), false);
      }
    }
  }

  void refreshTelemetry() {
    const QString path =
        QDir(projectRoot_).filePath("operator_ui/ros_telemetry.csv");
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      map_->setTelemetry(telemetry_);
      return;
    }
    Telemetry next;
    while (!file.atEnd()) {
      const auto parts = QString::fromUtf8(file.readLine())
                             .trimmed().split(QLatin1Char(','));
      if (parts.isEmpty()) continue;
      if (parts[0] == QStringLiteral("M") && parts.size() >= 9) {
        next.haveGps = parts[1] == QStringLiteral("1") ||
                       parts[1] == QStringLiteral("true");
        bool okLat = false, okLon = false, okAlt = false, okHeading = false;
        next.latitude = parts[2].toDouble(&okLat);
        next.longitude = parts[3].toDouble(&okLon);
        next.altitude = parts[4].toDouble(&okAlt);
        next.heading = parts[5].toDouble(&okHeading) && okHeading
                           ? parts[5].toDouble()
                           : -1.0;
        next.navState = parts[6];
        next.safetyState = parts[7];
        next.safetyStop = parts[8] == QStringLiteral("1") ||
                          parts[8] == QStringLiteral("true");
        next.haveGps = next.haveGps && okLat && okLon && okAlt &&
                       std::isfinite(next.latitude) &&
                       std::isfinite(next.longitude) &&
                       std::isfinite(next.altitude);
      } else if ((parts[0] == QStringLiteral("S") ||
                  parts[0] == QStringLiteral("E")) &&
                 parts.size() >= 3) {
        bool okLat = false, okLon = false;
        const double lat = parts[1].toDouble(&okLat);
        const double lon = parts[2].toDouble(&okLon);
        if (okLat && okLon && std::isfinite(lat) && std::isfinite(lon)) {
          auto &route = parts[0] == QStringLiteral("S")
                            ? next.stableRoute
                            : next.escapeRoute;
          route.emplace_back(lat, lon);
        }
      }
    }
    telemetry_ = std::move(next);
    gpsValue_->setText(telemetry_.haveGps
                           ? QStringLiteral("%1, %2 (%3 m)")
                                 .arg(telemetry_.latitude, 0, 'f', 7)
                                 .arg(telemetry_.longitude, 0, 'f', 7)
                                 .arg(telemetry_.altitude, 0, 'f', 1)
                           : QStringLiteral("GPS verisi bekleniyor"));
    navValue_->setText(telemetry_.navState);
    safetyValue_->setText(
        telemetry_.safetyStop
            ? QStringLiteral("%1 · DUR").arg(telemetry_.safetyState)
            : QStringLiteral("%1 · yol açık").arg(telemetry_.safetyState));
    safetyValue_->setStyleSheet(
        QStringLiteral("color: %1;").arg(telemetry_.safetyStop ? kRed : kGreen));
    map_->setTelemetry(telemetry_);
  }

  void refreshCameras() {
    for (const auto &[relativePath, label] : cameraPanels_) {
      const QString path = QDir(projectRoot_).filePath(relativePath);
      const QPixmap pixmap(path);
      if (!pixmap.isNull()) {
        label->setPixmap(pixmap.scaled(label->size(), Qt::KeepAspectRatio,
                                       Qt::SmoothTransformation));
      } else {
        label->setPixmap(QPixmap());
        label->setText(QStringLiteral("Görüntü bekleniyor"));
      }
    }
  }

  void loadRoute(const QString &path) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
      QMessageBox::warning(this, QStringLiteral("Harita"),
                           QStringLiteral("Rota dosyası okunamadı:\n%1").arg(path));
      return;
    }
    const QString headerLine = QString::fromUtf8(file.readLine()).trimmed();
    const auto headers = headerLine.split(QLatin1Char(','));
    int latIndex = headers.indexOf(QStringLiteral("lat"));
    int lonIndex = headers.indexOf(QStringLiteral("lon"));
    if (latIndex < 0) latIndex = headers.indexOf(QStringLiteral("latitude"));
    if (lonIndex < 0) lonIndex = headers.indexOf(QStringLiteral("longitude"));
    if (latIndex < 0 || lonIndex < 0) {
      QMessageBox::warning(this, QStringLiteral("Harita"),
                           QStringLiteral("CSV'de lat/lon sütunları bulunamadı."));
      return;
    }
    std::vector<QPointF> points;
    while (!file.atEnd()) {
      const auto values =
          QString::fromUtf8(file.readLine()).trimmed().split(QLatin1Char(','));
      if (values.size() <= std::max(latIndex, lonIndex)) continue;
      bool okLat = false, okLon = false;
      const double lat = values[latIndex].toDouble(&okLat);
      const double lon = values[lonIndex].toDouble(&okLon);
      if (okLat && okLon && std::isfinite(lat) && std::isfinite(lon)) {
        points.emplace_back(lat, lon);
      }
    }
    map_->setRoute(points);
    selectedRoute_ = path;
  }
};

}  // namespace

int main(int argc, char **argv) {
  QApplication app(argc, argv);
  OperatorWindow window;
  window.show();
  return app.exec();
}
