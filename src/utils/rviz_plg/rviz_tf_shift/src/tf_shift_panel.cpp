#include "tf_shift_panel.h"

#include <algorithm>
#include <cmath>

#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QPainter>
#include <QTimer>
#include <QVBoxLayout>

#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/ros_integration/ros_node_abstraction_iface.hpp>

namespace tf_shift_panel
{

    // DirectionalControlWidget implementation
    DirectionalControlWidget::DirectionalControlWidget(QWidget *parent)
        : QWidget(parent)
    {

        setFixedSize(200, 200);
        setMouseTracking(true);
        setFocusPolicy(Qt::StrongFocus);
    }

    bool DirectionalControlWidget::eventFilter(QObject *obj, QEvent *event)
    {
        if (obj != this)
            return QWidget::eventFilter(obj, event);

        if (event->type() == QEvent::KeyPress)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyPressEvent(keyEvent);
            return true;
        }
        else if (event->type() == QEvent::KeyRelease)
        {
            QKeyEvent *keyEvent = static_cast<QKeyEvent *>(event);
            keyReleaseEvent(keyEvent);
            return true;
        }
        return QWidget::eventFilter(obj, event);
    }

    void DirectionalControlWidget::paintEvent(QPaintEvent *event)
    {
        Q_UNUSED(event);
        QPainter painter(this);
        painter.setRenderHints(QPainter::Antialiasing | QPainter::SmoothPixmapTransform);

        QPoint centerPoint = rect().center();
        double radius = (std::min(width(), height()) - 20) / 2.0;
        drawRect_ = QRectF(centerPoint.x() - radius, centerPoint.y() - radius,
                           radius * 2, radius * 2);
        double arcHeight = radius / 2.0;

        // Draw base circle
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor("#EAEAEA"));
        painter.drawEllipse(drawRect_);

        // Draw directional sectors
        transShaped[0] = gradientArc(45.0, 90.0, arcHeight);  // Up
        transShaped[1] = gradientArc(225.0, 90.0, arcHeight); // Down
        transShaped[2] = gradientArc(135.0, 90.0, arcHeight); // Left
        transShaped[3] = gradientArc(315.0, 90.0, arcHeight); // Right

        painter.setBrush(QColor("#D0D0D0"));
        for (auto &path : transShaped)
        {
            painter.drawPath(path);
        }

        // Prepare rotation buttons
        double centerRadius = radius / 2.0;
        centerRect_ = QRectF(centerPoint.x() - centerRadius,
                             centerPoint.y() - centerRadius,
                             centerRadius * 2, centerRadius * 2);

        // Create semi-circle paths
        ccwPath_ = createSemiCircle(false); // Right half (CCW)
        cwPath_ = createSemiCircle(true);   // Left half (CW)

        // Draw rotation buttons
        painter.setBrush((pressedBtn_ == PressBtnType::CCW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(ccwPath_);

        painter.setBrush((pressedBtn_ == PressBtnType::CW) ? QColor(0, 0, 0, 63) : QColor("#D0D0D0"));
        painter.drawPath(cwPath_);

        // Draw symbols
        painter.setPen(QPen(Qt::black, 2));
        QFont font = painter.font();
        font.setPixelSize(16);
        painter.setFont(font);

        // Direction arrows
        painter.drawText(QRectF(drawRect_.x(), centerRect_.y(), radius / 2, radius),
                         Qt::AlignCenter, "〈");
        painter.drawText(QRectF(centerRect_.x(), drawRect_.y(), radius, radius / 2),
                         Qt::AlignCenter, "︿");
        painter.drawText(QRectF(centerRect_.topRight().x(), centerRect_.topRight().y(),
                                radius / 2, radius),
                         Qt::AlignCenter, "〉");
        painter.drawText(QRectF(centerRect_.bottomLeft().x(),
                                centerRect_.bottomLeft().y(), radius, radius / 2),
                         Qt::AlignCenter, "﹀");

        // Rotation arrows
        font.setPixelSize(24);
        painter.setFont(font);
        painter.drawText(cwPath_.boundingRect(), Qt::AlignCenter, "↻");
        painter.drawText(ccwPath_.boundingRect(), Qt::AlignCenter, "↺");

        // Highlight pressed area
        if (pressedBtn_ != PressBtnType::None &&
            (pressedBtn_ != PressBtnType::CCW && pressedBtn_ != PressBtnType::CW))
        {
            painter.setBrush(QColor(0, 0, 0, 63));
            int index = static_cast<int>(pressedBtn_) - 3;
            if (index >= 0 && index < 4)
            {
                painter.drawPath(transShaped[index]);
            }
        }
    }

    void DirectionalControlWidget::mousePressEvent(QMouseEvent *event)
    {
        if (event->button() == Qt::LeftButton)
        {
            QPoint point = event->pos();

            // Check rotation buttons first
            if (isPointInPath(point, ccwPath_))
            {
                pressedBtn_ = PressBtnType::CCW;
                requestShift(2, 0.017);
            }
            else if (isPointInPath(point, cwPath_))
            {
                pressedBtn_ = PressBtnType::CW;
                requestShift(2, -0.017);
            }
            else if (isPointInCircle(point, drawRect_.toRect()))
            {
                QPoint center = drawRect_.center().toPoint();
                double angle = atan2(point.y() - center.y(), point.x() - center.x());
                angle = -angle * (180.0 / M_PI);
                if (angle < 0)
                    angle += 360.0;

                if (angle < 45 || angle >= 315)
                {
                    pressedBtn_ = PressBtnType::Right;
                    requestShift(1, -0.05);
                }
                else if (angle >= 45 && angle < 135)
                {
                    pressedBtn_ = PressBtnType::Up;
                    requestShift(0, 0.05);
                }
                else if (angle >= 135 && angle < 225)
                {
                    pressedBtn_ = PressBtnType::Left;
                    requestShift(1, 0.05);
                }
                else if (angle >= 225 && angle < 315)
                {
                    pressedBtn_ = PressBtnType::Down;
                    requestShift(0, -0.05);
                }
            }
            update();
        }
        QWidget::mousePressEvent(event);
    }

    void DirectionalControlWidget::keyPressEvent(QKeyEvent *event)
    {
        switch (event->key())
        {
        case Qt::Key_W: // Up
            pressedBtn_ = PressBtnType::Up;
            requestShift(0, 0.05);
            break;
        case Qt::Key_S: // Down
            pressedBtn_ = PressBtnType::Down;
            requestShift(0, -0.05);
            break;
        case Qt::Key_A: // Left
            pressedBtn_ = PressBtnType::Left;
            requestShift(1, 0.05);
            break;
        case Qt::Key_D: // Right
            pressedBtn_ = PressBtnType::Right;
            requestShift(1, -0.05);
            break;
        case Qt::Key_Q: // Rotate CCW
            pressedBtn_ = PressBtnType::CCW;
            requestShift(2, 0.017);
            break;
        case Qt::Key_E: // Rotate CW
            pressedBtn_ = PressBtnType::CW;
            requestShift(2, -0.017);
            break;
        default:
            QWidget::keyPressEvent(event);
            return;
        }

        update(); // 刷新按钮高亮
    }

    void DirectionalControlWidget::mouseReleaseEvent(QMouseEvent *event)
    {
        if (pressedBtn_ != PressBtnType::None)
        {
            pressedBtn_ = PressBtnType::None;
            update();
        }
        QWidget::mouseReleaseEvent(event);
    }

    void DirectionalControlWidget::keyReleaseEvent(QKeyEvent *event)
    {
        Q_UNUSED(event);
        pressedBtn_ = PressBtnType::None;
        update();
    }
    bool DirectionalControlWidget::isPointInCircle(const QPoint &point, const QRect &rect)
    {
        QPoint center = rect.center();
        int dx = point.x() - center.x();
        int dy = point.y() - center.y();
        return (dx * dx + dy * dy) <= (rect.width() / 2 * rect.width() / 2);
    }

    bool DirectionalControlWidget::isPointInPath(const QPoint &point, const QPainterPath &path)
    {
        return path.contains(point);
    }

    QPainterPath DirectionalControlWidget::gradientArc(double startAngle, double angleLength, double arcHeight)
    {
        QPainterPath path;
        path.arcMoveTo(drawRect_, startAngle);
        path.arcTo(drawRect_, startAngle, angleLength);

        QPainterPath innerPath;
        innerPath.addEllipse(drawRect_.adjusted(arcHeight, arcHeight, -arcHeight, -arcHeight));

        return path - innerPath;
    }

    QPainterPath DirectionalControlWidget::createSemiCircle(bool left)
    {
        QPainterPath path;
        QRectF baseRect = centerRect_.adjusted(2, 2, -2, -2);

        if (left)
        {
            path.arcMoveTo(baseRect, 90);
            path.arcTo(baseRect, 90, 180);
        }
        else
        {
            path.arcMoveTo(baseRect, 270);
            path.arcTo(baseRect, 270, 180);
        }
        path.closeSubpath();
        return path;
    }

    void DirectionalControlWidget::requestShift(int axis, double delta)
    {
        // 控件只产生平面位姿增量，ROS 通信由面板统一处理。
        emit shiftRequested(axis == 0 ? delta : 0.0,
                            axis == 1 ? delta : 0.0,
                            axis == 2 ? delta : 0.0);
    }

    // Rviz2Panel implementation
    Rviz2Panel::Rviz2Panel(QWidget *parent)
        : rviz_common::Panel(parent)
    {
        QVBoxLayout *layout = new QVBoxLayout(this);
        controlWidget_ = new DirectionalControlWidget(this);
        controlWidget_->setEnabled(false);
        layout->addWidget(controlWidget_, 0, Qt::AlignHCenter);
        controlWidget_->installEventFilter(controlWidget_);

        QLabel *helpLabel = new QLabel(
            "点击方向盘后使用键盘：\n"
            "W/S：X ±0.05 m，A/D：Y ±0.05 m\n"
            "Q/E：逆/顺时针旋转 0.017 rad", this);
        helpLabel->setWordWrap(true);
        layout->addWidget(helpLabel);

        statusLabel_ = new QLabel("正在初始化 TF 调整面板…", this);
        statusLabel_->setWordWrap(true);
        layout->addWidget(statusLabel_);

        connect(controlWidget_, &DirectionalControlWidget::shiftRequested,
                this, &Rviz2Panel::publishShift);

        // 自动发现后启动的 modify 节点，不依赖 RViz 与节点的启动顺序。
        connectionTimer_ = new QTimer(this);
        connectionTimer_->setInterval(500);
        connect(connectionTimer_, &QTimer::timeout, this, &Rviz2Panel::updateConnectionState);
    }

    void Rviz2Panel::onInitialize()
    {
        const auto nodeAbstraction = getDisplayContext()->getRosNodeAbstraction().lock();
        if (!nodeAbstraction)
        {
            statusLabel_->setText("无法访问 RViz ROS 节点，请重新添加面板。");
            return;
        }

        const auto node = nodeAbstraction->get_raw_node();
        shiftPublisher_ = node->create_publisher<geometry_msgs::msg::Vector3>(
            "map_to_odom_shift", rclcpp::QoS(10).reliable().durability_volatile());

        updateConnectionState();
        connectionTimer_->start();
    }

    void Rviz2Panel::publishShift(double dx, double dy, double dyaw)
    {
        // 未连接时直接丢弃操作，避免节点启动后重放旧的调整命令。
        if (!shiftPublisher_ || shiftPublisher_->get_subscription_count() == 0)
        {
            updateConnectionState();
            return;
        }

        geometry_msgs::msg::Vector3 shift;
        shift.x = dx;
        shift.y = dy;
        shift.z = dyaw;
        shiftPublisher_->publish(shift);
    }

    void Rviz2Panel::updateConnectionState()
    {
        const bool connected = shiftPublisher_ && shiftPublisher_->get_subscription_count() > 0;
        controlWidget_->setEnabled(connected);
        statusLabel_->setText(connected
            ? "已连接，可调整 map → odom。"
            : "未连接，请先启动 modify_map_to_odom 节点。");
    }

} // namespace tf_shift_panel

PLUGINLIB_EXPORT_CLASS(tf_shift_panel::Rviz2Panel, rviz_common::Panel)
