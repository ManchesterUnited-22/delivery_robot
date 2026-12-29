#include <gz/gui/Application.hh>
#include <gz/gui/Plugin.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/GuiEvents.hh>

#include <gz/plugin/Register.hh>
#include <gz/transport/Node.hh>

#include <gz/rendering/Camera.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/RenderingIface.hh>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include <gz/msgs/image.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/msgs/pose_v.pb.h>
#include <gz/msgs/boolean.pb.h>

#include <QEvent>
#include <QImage>
#include <QTimer>
#include <QPointer>
#include <QCursor>
#include <QMouseEvent>
#include <QWheelEvent>
#include <QNativeGestureEvent>
#include <QQuickItem>
#include <QQuickWindow>
#include <QQmlContext>
#include <QQmlApplicationEngine>
#include <QQuickImageProvider>

#include <tinyxml2.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>


namespace delivery
{

using namespace std::chrono_literals;

constexpr double PI = 3.14159265358979323846;


// =====================================================
// CAMERA CONFIGURATION
// =====================================================

struct Orbit
{
    double azimuth = -140.0;
    double elevation = 40.0;
    double distance = 8.5;
};


struct Shared
{
    std::mutex mutex;

    QImage image;

    int frameNumber = 0;

    bool mainMap = false;
    bool robotReady = false;
    bool cameraReady = false;

    gz::math::Vector3d robot;

    Orbit robotOrbit;

    Orbit mapOrbit{-90.0, 89.8, 45.0};
};


// =====================================================
// IMAGE PROVIDER
// =====================================================

class PreviewProvider : public QQuickImageProvider
{
public:

    explicit PreviewProvider(
        std::shared_ptr<Shared> data
    )
        : QQuickImageProvider(QQuickImageProvider::Image),
          state(data)
    {
    }

    QImage requestImage(
        const QString &,
        QSize *size,
        const QSize &
    ) override
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        if (size)
            *size = state->image.size();

        return state->image;
    }

private:

    std::shared_ptr<Shared> state;
};


// =====================================================
// MAIN PLUGIN
// =====================================================

class DeliveryDualView final : public gz::gui::Plugin
{
    Q_OBJECT

    Q_PROPERTY(
        int frameNumber
        READ FrameNumber
        NOTIFY updated
    )

    Q_PROPERTY(
        bool mainMap
        READ MainMap
        NOTIFY updated
    )

    Q_PROPERTY(
        QString status
        READ Status
        NOTIFY updated
    )

public:

    DeliveryDualView()
    {
        connect(
            &refresh,
            &QTimer::timeout,
            this,
            [this]()
            {
                SetupInput();
                emit updated();
            }
        );
    }


    ~DeliveryDualView() override
    {
        refresh.stop();

        if (viewport)
            viewport->removeEventFilter(this);

        if (window)
            window->removeEventFilter(this);

        if (mainWindow)
            mainWindow->removeEventFilter(this);

        running.store(false);

        if (worker.joinable())
            worker.join();

        transport.reset();

        if (providerInstalled &&
            gz::gui::App() &&
            gz::gui::App()->Engine())
        {
            gz::gui::App()->Engine()
                ->removeImageProvider("deliverypreview");
        }
    }


    // =================================================
    // LOAD CONFIGURATION
    // =================================================

    void LoadConfig(
        const tinyxml2::XMLElement *config
    ) override
    {
        this->title = "Camera";

        if (config)
        {
            auto readString =
                [config](
                    const char *key,
                    std::string &value
                )
            {
                const auto *e =
                    config->FirstChildElement(key);

                if (e && e->GetText())
                    value = e->GetText();
            };

            auto readDouble =
                [config](
                    const char *key,
                    double &value
                )
            {
                const auto *e =
                    config->FirstChildElement(key);

                if (e)
                    e->QueryDoubleText(&value);
            };

            readString("world", world);
            readString("robot", robotName);
            readString("topic", imageTopic);
            readString("preview_model", previewModel);

            readDouble("center_x", centerX);
            readDouble("center_y", centerY);
            readDouble("altitude", altitude);
        }

        state->mapOrbit.distance = altitude;


        // Explicitly expose C++ object to QML.

        if (this->Context())
        {
            this->Context()->setContextProperty(
                "deliveryOrbit",
                this
            );
        }

        auto *engine = gz::gui::App()->Engine();

        engine->addImageProvider(
            "deliverypreview",
            new PreviewProvider(state)
        );

        providerInstalled = true;


        // Load main Gazebo window.

        mainWindow =
            gz::gui::App()
                ->findChild<gz::gui::MainWindow *>();

        if (mainWindow)
        {
            mainWindow->installEventFilter(this);

            window = mainWindow->QuickWindow();

            if (window)
                window->installEventFilter(this);
        }


        // Camera and image subscriptions are independent.

        SetupTransport();

        running.store(true);

        worker = std::thread(
            [this]()
            {
                PreviewLoop();
            }
        );

        refresh.start(100);

        std::cout
            << "[CAMERA] Orbit controller loaded"
            << std::endl;
    }


    // =================================================
    // QML PROPERTIES
    // =================================================

    int FrameNumber() const
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        return state->frameNumber;
    }


    bool MainMap() const
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        return state->mainMap;
    }


    QString Status() const
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        if (!state->cameraReady)
            return "Đang tìm robot trong Gazebo...";

        if (state->frameNumber == 0)
            return "Camera chính OK - đang chờ ảnh phụ";

        return "Camera sẵn sàng";
    }


    // =================================================
    // SWITCH CAMERA VIEW
    // =================================================

    Q_INVOKABLE void Swap()
    {
        {
            std::lock_guard<std::mutex> lock(state->mutex);

            state->mainMap = !state->mainMap;
        }

        emit updated();
    }


    // =================================================
    // ROTATE CAMERA
    // =================================================

    Q_INVOKABLE void Rotate(
        double azimuth,
        double elevation
    )
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        Orbit &orbit =
            state->mainMap
            ? state->mapOrbit
            : state->robotOrbit;

        orbit.azimuth = std::remainder(
            orbit.azimuth + azimuth,
            360.0
        );

        orbit.elevation = std::clamp(
            orbit.elevation + elevation,
            3.0,
            89.8
        );
    }


    // =================================================
    // ZOOM
    // =================================================

    Q_INVOKABLE void Zoom(double factor)
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        Orbit &orbit =
            state->mainMap
            ? state->mapOrbit
            : state->robotOrbit;

        orbit.distance = std::clamp(
            orbit.distance * factor,
            2.0,
            130.0
        );
    }


    // =================================================
    // RESET CURRENT VIEW
    // =================================================

    Q_INVOKABLE void ResetView()
    {
        std::lock_guard<std::mutex> lock(state->mutex);

        if (state->mainMap)
        {
            state->mapOrbit =
                Orbit{-90.0, 89.8, altitude};
        }
        else
        {
            state->robotOrbit =
                Orbit{-140.0, 40.0, 8.5};
        }
    }


signals:

    void updated();


private:

    // =================================================
    // FIND GAZEBO 3D VIEWPORT
    // =================================================

    static QQuickItem *FindRenderItem(
        QQuickItem *item
    )
    {
        if (!item)
            return nullptr;

        const QString className =
            item->metaObject()->className();

        if (
            className.contains("RenderWindowItem")
            || item->objectName() == "renderWindow"
        )
        {
            return item;
        }

        for (auto *child : item->childItems())
        {
            auto *result = FindRenderItem(child);

            if (result)
                return result;
        }

        return nullptr;
    }


    void SetupInput()
    {
        if (!window || viewport)
            return;

        viewport =
            FindRenderItem(window->contentItem());

        if (viewport)
        {
            viewport->installEventFilter(this);

            std::cout
                << "[CAMERA] Viewport input ready"
                << std::endl;
        }
    }


    bool CursorInsideViewport() const
    {
        if (!window || !viewport)
            return false;

        if (!viewport->isVisible())
            return false;

        const QPoint point =
            window->mapFromGlobal(QCursor::pos());

        const QPointF local =
            viewport->mapFromScene(QPointF(point));

        return viewport->contains(local);
    }


    // =================================================
    // TOUCHPAD AND MOUSE
    // =================================================

    bool eventFilter(
        QObject *object,
        QEvent *event
    ) override
    {
        // All rendering API calls stay in render thread.

        if (
            event->type()
            == gz::gui::events::Render::kType
        )
        {
            UpdateCamera();

            return false;
        }


        if (
            object != window.data()
            && object != viewport.data()
        )
        {
            return false;
        }

        const bool inside = CursorInsideViewport();


        // TWO-FINGER SWIPE / TOUCHPAD SCROLL

        if (event->type() == QEvent::Wheel && inside)
        {
            auto *wheel =
                static_cast<QWheelEvent *>(event);

            QPoint delta = wheel->pixelDelta();

            double amount;

            if (!delta.isNull())
            {
                amount =
                    std::abs(delta.x()) >= std::abs(delta.y())
                    ? delta.x()
                    : delta.y();

                amount *= 0.35;
            }
            else
            {
                delta = wheel->angleDelta();

                amount =
                    std::abs(delta.x()) >= std::abs(delta.y())
                    ? delta.x()
                    : delta.y();

                amount = amount / 120.0 * 12.0;
            }

            Rotate(-amount, 0.0);

            event->accept();

            return true;
        }


        // NATIVE TOUCHPAD GESTURES

        if (
            event->type() == QEvent::NativeGesture
            && inside
        )
        {
            auto *gesture =
                static_cast<QNativeGestureEvent *>(event);

            if (
                gesture->gestureType()
                == Qt::RotateNativeGesture
            )
            {
                Rotate(-gesture->value(), 0.0);
            }

            else if (
                gesture->gestureType()
                == Qt::ZoomNativeGesture
            )
            {
                Zoom(
                    std::exp(-gesture->value())
                );
            }

            event->accept();

            return true;
        }


        // LEFT BUTTON DRAG - NO SHIFT REQUIRED

        if (
            event->type() == QEvent::MouseButtonPress
            && inside
        )
        {
            auto *mouse =
                static_cast<QMouseEvent *>(event);

            if (mouse->button() == Qt::LeftButton)
            {
                dragging = true;

                lastMouse = QCursor::pos();

                event->accept();

                return true;
            }
        }


        if (
            event->type() == QEvent::MouseMove
            && dragging
        )
        {
            const QPoint current = QCursor::pos();

            const QPoint delta =
                current - lastMouse;

            lastMouse = current;

            Rotate(
                -delta.x() * 0.35,
                delta.y() * 0.28
            );

            event->accept();

            return true;
        }


        if (
            event->type() == QEvent::MouseButtonRelease
            && dragging
        )
        {
            dragging = false;

            event->accept();

            return true;
        }

        if (event->type() == QEvent::WindowDeactivate)
            dragging = false;

        return false;
    }


    // =================================================
    // TRANSPORT SUBSCRIPTIONS
    // =================================================

    void SetupTransport()
    {
        transport =
            std::make_unique<gz::transport::Node>();

        auto shared = state;


        // RECEIVE PREVIEW IMAGES

        std::function<void(const gz::msgs::Image &)>
            onImage =
                [shared](const gz::msgs::Image &msg)
        {
            const int w =
                static_cast<int>(msg.width());

            const int h =
                static_cast<int>(msg.height());

            if (
                w <= 0 || h <= 0
                || w > 4096 || h > 4096
            )
            {
                return;
            }

            int stride =
                static_cast<int>(msg.step());

            if (stride <= 0)
            {
                stride = static_cast<int>(
                    msg.data().size() / h
                );
            }

            QImage::Format format =
                QImage::Format_Invalid;

            bool swapRGB = false;

            int channels = 0;


            // Support multiple pixel formats.

            switch (msg.pixel_format_type())
            {
                case gz::msgs::RGB_INT8:

                    format = QImage::Format_RGB888;
                    channels = 3;
                    break;


                case gz::msgs::BGR_INT8:

                    format = QImage::Format_RGB888;
                    channels = 3;
                    swapRGB = true;
                    break;


                case gz::msgs::RGBA_INT8:

                    format = QImage::Format_RGBA8888;
                    channels = 4;
                    break;


                case gz::msgs::L_INT8:

                    format = QImage::Format_Grayscale8;
                    channels = 1;
                    break;


                default:

                    // Fallback for tightly packed images.

                    if (stride == w * 3)
                    {
                        format = QImage::Format_RGB888;
                        channels = 3;
                    }
                    else if (stride == w * 4)
                    {
                        format = QImage::Format_RGBA8888;
                        channels = 4;
                    }
                    else if (stride == w)
                    {
                        format = QImage::Format_Grayscale8;
                        channels = 1;
                    }

                    break;
            }


            if (
                format == QImage::Format_Invalid
                || stride < w * channels
                || msg.data().size()
                    < static_cast<size_t>(stride) * h
            )
            {
                return;
            }

            QImage frame(
                reinterpret_cast<const uchar *>(
                    msg.data().data()
                ),
                w,
                h,
                stride,
                format
            );

            QImage copy = frame.copy();

            if (swapRGB)
                copy = copy.rgbSwapped();

            {
                std::lock_guard<std::mutex>
                    lock(shared->mutex);

                if (shared->frameNumber == 0)
                {
                    std::cout
                        << "[CAMERA] First preview frame: "
                        << w << "x" << h
                        << " format="
                        << msg.pixel_format_type()
                        << std::endl;
                }

                shared->image = copy;

                ++shared->frameNumber;
            }
        };

        transport->Subscribe(
            imageTopic,
            onImage
        );


        // FALLBACK ROBOT POSE

        auto name = robotName;

        std::function<void(const gz::msgs::Pose_V &)>
            onPose =
                [shared, name](
                    const gz::msgs::Pose_V &msg
                )
        {
            for (const auto &pose : msg.pose())
            {
                if (pose.name() != name)
                    continue;

                const auto &p = pose.position();

                std::lock_guard<std::mutex>
                    lock(shared->mutex);

                shared->robot.Set(
                    p.x(),
                    p.y(),
                    p.z()
                );

                shared->robotReady = true;

                return;
            }
        };

        transport->Subscribe(
            "/world/" + world + "/dynamic_pose/info",
            onPose
        );

        transport->Subscribe(
            "/world/" + world + "/pose/info",
            onPose
        );
    }


    // =================================================
    // SPHERICAL ORBIT CALCULATION
    // =================================================

    static gz::math::Pose3d OrbitPose(
        const gz::math::Vector3d &target,
        const Orbit &orbit
    )
    {
        const double az =
            orbit.azimuth * PI / 180.0;

        const double el =
            orbit.elevation * PI / 180.0;

        const double r = orbit.distance;

        const double x =
            target.X() + r * std::cos(el) * std::cos(az);

        const double y =
            target.Y() + r * std::cos(el) * std::sin(az);

        const double z =
            target.Z() + r * std::sin(el);

        return gz::math::Pose3d(
            x,
            y,
            z,
            0.0,
            el,
            az + PI
        );
    }


    // =================================================
    // FIND MAIN CAMERA
    // =================================================

    void FindCamera(
        const gz::rendering::ScenePtr &scene
    )
    {
        if (camera)
            return;

        for (
            unsigned int i = 0;
            i < scene->NodeCount();
            ++i
        )
        {
            auto node = scene->NodeByIndex(i);

            auto cam =
                std::dynamic_pointer_cast<
                    gz::rendering::Camera
                >(node);

            if (!cam)
                continue;

            if (!camera)
                camera = cam;

            if (node->HasUserData("user-camera"))
            {
                camera = cam;
                break;
            }
        }

        if (camera)
        {
            camera->SetTrackTarget(nullptr);

            camera->SetFollowTarget(nullptr);

            std::cout
                << "[CAMERA] Main camera found"
                << std::endl;
        }
    }


    // =================================================
    // TRACK ROBOT AND KEEP IT AS THE ORBIT CENTER
    // =================================================

    void UpdateCamera()
    {
        auto scene =
            gz::rendering::sceneFromFirstRenderEngine();

        if (!scene)
            return;

        FindCamera(scene);

        if (!camera)
            return;


        // Use robot position directly from rendered scene.

        auto robotNode =
            scene->NodeByName(robotName);

        if (!robotNode && (++searchCounter % 30 == 0))
        {
            const std::string suffix =
                "::" + robotName;

            for (
                unsigned int i = 0;
                i < scene->NodeCount();
                ++i
            )
            {
                auto node = scene->NodeByIndex(i);

                if (!node)
                    continue;

                const std::string name = node->Name();

                if (
                    name == robotName
                    || (
                        name.size() >= suffix.size()
                        && name.compare(
                            name.size() - suffix.size(),
                            suffix.size(),
                            suffix
                        ) == 0
                    )
                )
                {
                    resolvedRobotName = name;

                    robotNode = node;

                    break;
                }
            }
        }

        if (!robotNode && !resolvedRobotName.empty())
        {
            robotNode =
                scene->NodeByName(resolvedRobotName);
        }


        gz::math::Vector3d target;

        Orbit orbit;

        {
            std::lock_guard<std::mutex> lock(state->mutex);

            if (robotNode)
            {
                state->robot =
                    robotNode->WorldPosition();

                state->robotReady = true;
            }

            if (state->mainMap)
            {
                target.Set(
                    centerX,
                    centerY,
                    0.0
                );

                orbit = state->mapOrbit;
            }
            else
            {
                if (!state->robotReady)
                    return;

                target = state->robot;

                target.Z(target.Z() + 0.65);

                orbit = state->robotOrbit;
            }

            if (!state->cameraReady)
            {
                std::cout
                    << "[CAMERA] Orbit center ready"
                    << std::endl;
            }

            state->cameraReady = true;
        }


        // Always aim at the robot, but preserve user angles.

        camera->SetWorldPose(
            OrbitPose(target, orbit)
        );
    }


    // =================================================
    // CHANGE PREVIEW CAMERA POSITION
    // =====================================================

    bool MovePreview(
        gz::transport::Node &node,
        const gz::math::Pose3d &pose
    )
    {
        gz::msgs::Pose request;

        request.set_name(previewModel);

        request.mutable_position()->set_x(
            pose.Pos().X()
        );

        request.mutable_position()->set_y(
            pose.Pos().Y()
        );

        request.mutable_position()->set_z(
            pose.Pos().Z()
        );

        request.mutable_orientation()->set_x(
            pose.Rot().X()
        );

        request.mutable_orientation()->set_y(
            pose.Rot().Y()
        );

        request.mutable_orientation()->set_z(
            pose.Rot().Z()
        );

        request.mutable_orientation()->set_w(
            pose.Rot().W()
        );

        gz::msgs::Boolean reply;

        bool result = false;

        return node.Request(
            "/world/" + world + "/set_pose",
            request,
            500,
            reply,
            result
        ) && result && reply.data();
    }


    // =================================================
    // LOW-FREQUENCY SECONDARY CAMERA
    // =================================================

    void PreviewLoop()
    {
        gz::transport::Node node;

        bool previousMainMap = false;

        bool havePreviousRobot = false;

        gz::math::Vector3d previousRobot;

        while (running.load())
        {
            bool mainMap;

            bool haveRobot;

            gz::math::Vector3d robot;

            Orbit robotOrbit;

            {
                std::lock_guard<std::mutex>
                    lock(state->mutex);

                mainMap = state->mainMap;

                haveRobot = state->robotReady;

                robot = state->robot;

                robotOrbit = state->robotOrbit;
            }


            // Main screen shows map.
            // Small screen follows robot.

            if (mainMap && haveRobot)
            {
                if (
                    !previousMainMap
                    || !havePreviousRobot
                    || (robot - previousRobot).Length() > 0.05
                )
                {
                    robot.Z(robot.Z() + 0.65);

                    const auto pose =
                        OrbitPose(robot, robotOrbit);

                    if (MovePreview(node, pose))
                    {
                        previousMainMap = true;

                        previousRobot = robot;

                        previousRobot.Z(
                            previousRobot.Z() - 0.65
                        );

                        havePreviousRobot = true;
                    }
                }
            }


            // Main screen follows robot.
            // Small screen shows full campus.

            else if (!mainMap && previousMainMap)
            {
                const auto pose =
                    OrbitPose(
                        gz::math::Vector3d(
                            centerX,
                            centerY,
                            0.0
                        ),
                        Orbit{
                            -90.0,
                            89.8,
                            altitude
                        }
                    );

                if (MovePreview(node, pose))
                {
                    previousMainMap = false;

                    havePreviousRobot = false;
                }
            }

            std::this_thread::sleep_for(200ms);
        }
    }


    // =================================================
    // MEMBERS
    // =================================================

    std::shared_ptr<Shared> state =
        std::make_shared<Shared>();

    std::unique_ptr<gz::transport::Node> transport;

    gz::rendering::CameraPtr camera;

    QPointer<gz::gui::MainWindow> mainWindow;

    QPointer<QQuickWindow> window;

    QPointer<QQuickItem> viewport;

    QTimer refresh;

    std::thread worker;

    std::atomic<bool> running{false};

    bool providerInstalled = false;

    bool dragging = false;

    QPoint lastMouse;

    unsigned int searchCounter = 0;

    std::string resolvedRobotName;

    std::string world = "delivery_world";

    std::string robotName = "delivery_robot";

    std::string imageTopic = "/delivery/preview";

    std::string previewModel = "delivery_preview_camera";

    double centerX = 6.0;

    double centerY = 4.0;

    double altitude = 45.0;
};

}


GZ_ADD_PLUGIN(
    delivery::DeliveryDualView,
    gz::gui::Plugin
)

#include "DeliveryDualView.moc"