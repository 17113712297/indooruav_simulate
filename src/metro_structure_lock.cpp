#include <set>
#include <string>

#include <QTimer>
#include <QTreeWidget>

#include <gazebo/common/Events.hh>
#include <gazebo/gui/GuiIface.hh>
#include <gazebo/gui/GuiPlugin.hh>
#include <gazebo/gui/MainWindow.hh>
#include <gazebo/rendering/Scene.hh>
#include <gazebo/rendering/UserCamera.hh>
#include <gazebo/rendering/Visual.hh>

namespace gazebo
{
namespace
{
void DisablePicking(const rendering::VisualPtr& visual)
{
    const auto flags = visual->GetVisibilityFlags();
    if (flags & GZ_VISIBILITY_SELECTABLE)
    {
        visual->SetVisibilityFlags(flags & ~GZ_VISIBILITY_SELECTABLE);
    }
    for (unsigned int index = 0; index < visual->GetChildCount(); ++index)
    {
        DisablePicking(visual->GetChild(index));
    }
}
}

class MetroStructureLock : public GUIPlugin
{
public:
    MetroStructureLock()
    {
        setFixedSize(0, 0);
    }

    void Load(sdf::ElementPtr sdf) override
    {
        if (!sdf || !sdf->HasElement("model"))
        {
            return;
        }
        for (auto element = sdf->GetElement("model"); element; element = element->GetNextElement("model"))
        {
            models_.insert(element->Get<std::string>());
        }
        pre_render_ = event::Events::ConnectPreRender([this]() { LockSceneVisuals(); });

        auto* timer = new QTimer(this);
        connect(timer, &QTimer::timeout, this, [this, timer]() {
            auto* window = gui::get_main_window();
            auto* tree = window ? window->findChild<QTreeWidget*>("modelTreeWidget") : nullptr;
            if (tree)
            {
                LockModelTree(tree);
                connect(tree->model(), &QAbstractItemModel::rowsInserted, this,
                        [this, tree]() { LockModelTree(tree); }, Qt::QueuedConnection);
                timer->stop();
            }
        });
        timer->start(100);
    }

private:
    void LockSceneVisuals() const
    {
        const auto camera = gui::get_active_camera();
        const auto scene = camera ? camera->GetScene() : nullptr;
        if (!scene)
        {
            return;
        }
        for (const auto& name : models_)
        {
            const auto visual = scene->GetVisual(name);
            if (visual)
            {
                DisablePicking(visual);
            }
        }
    }

    void LockModelTree(QTreeWidget* tree) const
    {
        // Gazebo stores the entity name in UserRole. Lock its row and all link rows.
        for (QTreeWidgetItemIterator item(tree); *item; ++item)
        {
            if (models_.count((*item)->data(0, Qt::UserRole).toString().toStdString()))
            {
                (*item)->setDisabled(true);
            }
        }
    }

    std::set<std::string> models_;
    event::ConnectionPtr pre_render_;
};

GZ_REGISTER_GUI_PLUGIN(MetroStructureLock)
}
