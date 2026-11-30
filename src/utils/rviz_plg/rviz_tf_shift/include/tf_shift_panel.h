#ifndef TF_SHIFT_PANEL_HPP
#define TF_SHIFT_PANEL_HPP

#include <QWidget>
#include <QPainterPath>

#include <geometry_msgs/msg/vector3.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/panel.hpp>

class QLabel;
class QTimer;

namespace tf_shift_panel
{

    class DirectionalControlWidget : public QWidget
    {
        Q_OBJECT
    public:
        explicit DirectionalControlWidget(QWidget *parent = nullptr);

    signals:
        void shiftRequested(double dx, double dy, double dyaw);

    protected:
        void paintEvent(QPaintEvent *event) override;
        void mousePressEvent(QMouseEvent *event) override;
        void mouseReleaseEvent(QMouseEvent *event) override;
        void keyPressEvent(QKeyEvent *event) override;
        void keyReleaseEvent(QKeyEvent *event) override;
        bool eventFilter(QObject *obj, QEvent *event) override;

    private:
        enum class PressBtnType
        {
            None,
            CCW, // Counter Clockwise
            CW,  // Clockwise
            Up,
            Down,
            Left,
            Right
        };

        PressBtnType pressedBtn_ = PressBtnType::None;

        QRectF drawRect_;
        QRectF centerRect_;
        QPainterPath transShaped[4];
        QPainterPath ccwPath_;
        QPainterPath cwPath_;

        void requestShift(int axis, double delta);

        bool isPointInCircle(const QPoint &point, const QRect &rect);
        bool isPointInPath(const QPoint &point, const QPainterPath &path);
        QPainterPath gradientArc(double startAngle, double angleLength, double arcHeight);
        QPainterPath createSemiCircle(bool left);
    };

    class Rviz2Panel : public rviz_common::Panel
    {
        Q_OBJECT
    public:
        explicit Rviz2Panel(QWidget *parent = nullptr);
        void onInitialize() override;

    private:
        void publishShift(double dx, double dy, double dyaw);
        void updateConnectionState();

        DirectionalControlWidget *controlWidget_;
        QLabel *statusLabel_;
        QTimer *connectionTimer_;
        rclcpp::Publisher<geometry_msgs::msg::Vector3>::SharedPtr shiftPublisher_;
    };

} // namespace tf_shift_panel

#endif // TF_SHIFT_PANEL_HPP
