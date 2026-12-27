#pragma once

#include <algorithm>
#include <cstdio>
#include <memory>
#include <set>

#include <QGLWidget>
#include <QLabel>
#include <QLayout>
#include <QPainter>
#include <QPainterPath>
#include <QResizeEvent>
#include <QStyle>
#include <QStyleOption>

#include <rj_geometry/point.hpp>
#include <rj_geometry/ssl_ball_constants.hpp>
#include <rj_geometry/ssl_robot_constants.hpp>
#include <rj_geometry/transform_matrix.hpp>
#include <rj_geometry/util.hpp>
#include <rj_planning/primitives/motion_constraints.hpp>
#include <rj_vision_filter/field_dimensions.hpp>

#include "rj_ui/ui_frame.hpp"
#include "rj_ui/vision_dot_pattern.hpp"

/** class that performs drawing of log data onto the field */
class FieldView : public QWidget {
public:
    FieldView(QWidget* parent = nullptr);

    void layerVisible(int i, bool value) {
        if (i >= 0 && i < _layerVisible.size()) {
            _layerVisible[i] = value;
        } else if (i >= _layerVisible.size()) {
            _layerVisible.resize(i + 1);
            _layerVisible[i] = value;
        }
    }

    bool layerVisible(int i) const {
        if (i < _layerVisible.size()) {
            return _layerVisible[i];
        } else {
            return false;
        }
    }

    void setHistory(std::vector<std::shared_ptr<rj_ui::UIFrame>>&& value) {
        _history = std::move(value);
        if (!_history.empty() && _history.back() != nullptr &&
            _history.back()->field_dimensions != field_dimensions_) {
            field_dimensions_ = _history.back()->field_dimensions;
            updateGeometry();
        }
    }

    void rotate(int value);

    const rj_geometry::TransformMatrix& getTeamToWorld() const {
        return _teamToWorld;
    }

    // True if this control is showing live (vs. historical) data.
    // If false, it will draw a red border.
    bool live{};

    bool showCoords;
    bool showDotPatterns;
    bool showTeamNames;

protected:
    virtual void paintEvent(QPaintEvent* e) override;
    virtual void resizeEvent(QResizeEvent* e) override;
    virtual void enterEvent(QEvent*) override;
    virtual void leaveEvent(QEvent*) override;
    virtual void mouseMoveEvent(QMouseEvent*) override;

    virtual void drawWorldSpace(QPainter& p);
    virtual void drawTeamSpace(QPainter& p);

    void drawText(QPainter& p, QPointF pos, const QString& text,
                  bool center = true) const;
    void drawField(QPainter& p, const std::shared_ptr<rj_ui::UIFrame>& frame);
    void drawRobot(QPainter& p, bool blueRobot, int ID, QPointF pos,
                   float theta, bool hasBall = false, bool faulty = false);
    void drawCoords(QPainter& p);

    /**
     * \brief Draws a pink line (by default) that extends in the robot's heading
     * @param painter
     * @param pos
     * @param theta
     * @param heading_color
     * @param heading_line_len
     */
    static void drawRobotHeading(QPainter* painter, QPointF pos, float theta,
                                 const QColor& heading_color = {0xffc1da},
                                 float heading_line_len = 0.5);

protected:
    /**
     * @brief Converts a 32-bit color value to a QColor object.
     *
     * @param value The 32-bit color value to convert.
     * @return constexpr QColor
     */
    constexpr QColor qcolor(uint32_t value) {
        return QColor(static_cast<uint8_t>(value >> 24), static_cast<uint8_t>(value >> 16),
                      static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value));
    }

    /**
     * @brief Converts a rj_geometry::Point to a QPointF.
     *
     * @param pt The rj_geometry::Point to convert.
     * @return constexpr QPointF
     */
    QPointF qpointf(const rj_geometry::Point& pt) const { return QPointF(pt.x(), pt.y()); }

    rj_geometry::Point point_from_qpoint(const QPoint& point) const {
        return rj_geometry::Point(static_cast<double>(point.x()), static_cast<double>(point.y()));
    }

    // Returns a pointer to the most recent frame, or null if none is available.
    std::shared_ptr<rj_ui::UIFrame> currentFrame();

    // Dimensions of the field being drawn, taken from the latest UIFrame.
    FieldDimensions field_dimensions_;

    // Coordinate transformations
    rj_geometry::TransformMatrix _screenToWorld;
    rj_geometry::TransformMatrix _worldToTeam;
    rj_geometry::TransformMatrix _teamToWorld;

    // Label used to display current coordinates of mouse
    QLabel* _posLabel{};

    // Rotation of the field in 90-degree increments (0 to 3).
    int _rotate;

    // How many degrees to rotate text so it shows up the right way on screen
    int _textRotation{};

    std::vector<std::shared_ptr<rj_ui::UIFrame>> _history;

    QVector<bool> _layerVisible;
};
