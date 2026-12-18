// Client-side cutaway and read-only navigation overlays. Never modifies sensors.
#include <gz/gui/Plugin.hh>
#include <gz/gui/Application.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Visual.hh>
#include <gz/rendering/Marker.hh>
#include <gz/rendering/Material.hh>
#include <gz/plugin/Register.hh>
#include <QFile>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonArray>
#include <QTimer>
#include <QQuickWindow>
#include <QImage>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <set>
#include <string>

class EchoMissionView : public gz::gui::Plugin
{
  Q_OBJECT
  Q_PROPERTY(QString telemetry READ telemetry NOTIFY telemetryChanged)
  Q_PROPERTY(bool showMotion READ showMotion WRITE setShowMotion NOTIFY viewChanged)
  Q_PROPERTY(bool showRoute READ showRoute WRITE setShowRoute NOTIFY viewChanged)
  Q_PROPERTY(bool showTrail READ showTrail WRITE setShowTrail NOTIFY viewChanged)
  Q_PROPERTY(bool showLidar READ showLidar WRITE setShowLidar NOTIFY viewChanged)
  Q_PROPERTY(bool showMap READ showMap WRITE setShowMap NOTIFY viewChanged)
  Q_PROPERTY(bool showWaypoint READ showWaypoint WRITE setShowWaypoint NOTIFY viewChanged)
 public:
  QString telemetry() const {std::lock_guard<std::mutex> lock(mutex);return navText;}
  bool showMotion() const{return motionFlag;} void setShowMotion(bool v){motionFlag=v;visualDirty=true;emit viewChanged();}
  bool showRoute() const{return routeFlag;} void setShowRoute(bool v){routeFlag=v;visualDirty=true;emit viewChanged();}
  bool showTrail() const{return trailFlag;} void setShowTrail(bool v){trailFlag=v;visualDirty=true;emit viewChanged();}
  bool showLidar() const{return lidarFlag;} void setShowLidar(bool v){lidarFlag=v;visualDirty=true;emit viewChanged();}
  bool showMap() const{return mapFlag;} void setShowMap(bool v){mapFlag=v;visualDirty=true;emit viewChanged();}
  bool showWaypoint() const{return waypointFlag;} void setShowWaypoint(bool v){waypointFlag=v;visualDirty=true;emit viewChanged();}
 signals:
  void telemetryChanged();
  void viewChanged();
 private:
  struct Layer {gz::rendering::VisualPtr visual;gz::rendering::MarkerPtr marker;};
  void LoadConfig(const tinyxml2::XMLElement *) override
  {
    this->title="Search and return · measured navigation";
    auto window=gz::gui::App()->findChild<gz::gui::MainWindow *>();
    if(window)window->installEventFilter(this);
    auto timer=new QTimer(this);
    connect(timer,&QTimer::timeout,this,[this](){
      const char *path=std::getenv("ECHORESCUE_NAV_VIEW");if(!path)return;
      QFile file(QString::fromUtf8(path));if(!file.open(QIODevice::ReadOnly))return;
      auto data=file.readAll();auto document=QJsonDocument::fromJson(data);
      if(!document.isObject())return;
      auto object=document.object();
      {std::lock_guard<std::mutex> lock(mutex);if(object.value("sequence")==nav.value("sequence") && object.value("episode")==nav.value("episode"))return;nav=object;navText=QString::fromUtf8(data);visualDirty=true;}
      emit telemetryChanged();
      if(!finalScreenshotSaved && object.value("phase").toString()=="inspection"){
        finalScreenshotSaved=true;
        QTimer::singleShot(300,this,[this](){
          const char *path=std::getenv("ECHORESCUE_MISSION_FINAL_SCREENSHOT");
          auto window=gz::gui::App()->findChild<gz::gui::MainWindow *>();
          if(path && window){auto image=window->QuickWindow()->grabWindow();if(image.isNull() || !image.save(QString::fromUtf8(path)))finalScreenshotSaved=false;}
        });
      }
      if(!screenshotSaved && object.value("sequence").toInt()>=5 && !object.value("route").toArray().isEmpty() && (!object.value("dynamic").toBool() || !object.value("motion_prediction").toArray().isEmpty())){
        if(const char *path=std::getenv("ECHORESCUE_NAV_SCREENSHOT")){
          auto window=gz::gui::App()->findChild<gz::gui::MainWindow *>();
          if(window){auto image=window->QuickWindow()->grabWindow();if(!image.isNull())screenshotSaved=image.save(QString::fromUtf8(path));}
        }
      }
    });
    timer->start(200);
  }
  Layer createLayer(const gz::rendering::ScenePtr &scene,const std::string &name,gz::rendering::MarkerType type,const gz::math::Color &color,double size)
  {
    Layer layer;layer.visual=scene->CreateVisual("EchoNavOverlay_"+name);layer.marker=scene->CreateMarker();
    layer.marker->SetType(type);layer.marker->SetSize(size);layer.marker->SetLayer(10);
    layer.visual->AddGeometry(layer.marker);
    auto material=scene->CreateMaterial("EchoNavMaterial_"+name);
    material->SetAmbient(color);material->SetDiffuse(color);material->SetEmissive(color);
    material->SetLightingEnabled(false);material->SetCastShadows(false);
    material->SetDepthCheckEnabled(false);material->SetDepthWriteEnabled(false);
    layer.visual->SetMaterial(material);scene->RootVisual()->AddChild(layer.visual);
    return layer;
  }
  void points(Layer &layer,const QJsonArray &array,const gz::math::Color &color,bool visible)
  {
    layer.visual->SetVisible(visible);layer.marker->ClearPoints();
    if(!visible)return;
    for(const auto &item:array){auto p=item.toArray();if(p.size()==3)layer.marker->AddPoint(p[0].toDouble(),p[1].toDouble(),p[2].toDouble(),color);}
  }
  bool eventFilter(QObject *,QEvent *event) override
  {
    if(event->type()!=gz::gui::events::Render::kType)return false;
    auto scene=gz::rendering::sceneFromFirstRenderEngine();if(!scene)return false;
    std::set<int> hidden;unsigned opaque=0;
    for(unsigned i=0;i<scene->VisualCount();++i){
      auto visual=scene->VisualByIndex(i);if(!visual)continue;const auto name=visual->Name();
      if(name.find("GREEN_GOAL")!=std::string::npos){visual->SetVisible(false);visual->SetVisibilityFlags(0);}
      for(int boundary=1;boundary<=5;++boundary){
        const std::string token="obstacle_"+std::to_string(boundary);
        if(name==token || name.find(token+"::")!=std::string::npos || name.find("/"+token+"/")!=std::string::npos || (name.size()>token.size() && name.compare(name.size()-token.size(),token.size(),token)==0)){
          visual->SetVisible(false);visual->SetVisibilityFlags(0);hidden.insert(boundary);if(visual->VisibilityFlags()!=0)++opaque;
        }
      }
    }
    QJsonObject snapshot;{std::lock_guard<std::mutex> lock(mutex);snapshot=nav;}
    if(!snapshot.isEmpty() && (!routeLine.visual || visualDirty.exchange(false))){
      if(!routeLine.visual){
        motion=createLayer(scene,"motion_prediction",gz::rendering::MT_LINE_LIST,{.75,.4,1.,1.},1.);
        routeLine=createLayer(scene,"route",gz::rendering::MT_LINE_STRIP,{1.,.92,.15,1.},1.);
        routeDots=createLayer(scene,"route_dots",gz::rendering::MT_POINTS,{1.,.92,.15,1.},6.);
        trail=createLayer(scene,"trail",gz::rendering::MT_LINE_STRIP,{.1,.9,1.,1.},1.);
        lidar=createLayer(scene,"lidar",gz::rendering::MT_POINTS,{1.,.65,.2,1.},3.);
        echo=createLayer(scene,"acoustic",gz::rendering::MT_POINTS,{.8,.55,1.,1.},4.);
        goal=createLayer(scene,"mission_goal",gz::rendering::MT_SPHERE,{.1,1.,.4,1.},1.);goal.visual->SetLocalScale(.3,.3,.3);
        map=createLayer(scene,"map",gz::rendering::MT_POINTS,{1.,.3,.5,1.},4.);
        waypoint=createLayer(scene,"waypoint",gz::rendering::MT_SPHERE,{1.,.2,.9,1.},1.);
        waypoint.visual->SetLocalScale(.24,.24,.24);
      }
      auto route=snapshot.value("route").toArray();
      if(!route.isEmpty())route.prepend(snapshot.value("position"));
      points(routeLine,route,{1.,.92,.15,1.},routeFlag);points(routeDots,route,{1.,.92,.15,1.},routeFlag);
      points(motion,snapshot.value("motion_prediction").toArray(),{.75,.4,1.,1.},motionFlag);
      points(trail,snapshot.value("trail").toArray(),{.1,.9,1.,1.},trailFlag);
      points(lidar,snapshot.value("lidar_world").toArray(),{1.,.65,.2,1.},lidarFlag);
      points(echo,snapshot.value("acoustic_world").toArray(),{.8,.55,1.,1.},lidarFlag);
      auto target=snapshot.value("goal").toArray();goal.visual->SetVisible(target.size()==3);
      if(target.size()==3)goal.visual->SetLocalPosition(target[0].toDouble(),target[1].toDouble(),target[2].toDouble());
      points(map,snapshot.value("map_points").toArray(),{1.,.3,.5,1.},mapFlag);
      auto p=snapshot.value("waypoint").toArray();waypoint.visual->SetVisible(waypointFlag && p.size()==3);
      if(p.size()==3)waypoint.visual->SetLocalPosition(p[0].toDouble(),p[1].toDouble(),p[2].toDouble());
      displayedSequence=snapshot.value("sequence").toInt();
    }
    ++frames;auto now=std::chrono::steady_clock::now();
    if(now-lastAudit>std::chrono::seconds(1)){
      if(const char *path=std::getenv("ECHORESCUE_CUTAWAY_AUDIT")){
        std::ofstream out(path);out<<"{\"render_frames\":"<<frames<<",\"hidden_boundaries\":"<<hidden.size()<<",\"still_visible\":"<<opaque<<",\"nav_sequence\":"<<displayedSequence<<",\"motion_segments\":"<<(motionFlag?snapshot.value("motion_prediction").toArray().size()/2:0)<<",\"overlay_ready\":"<<(routeLine.visual?"true":"false")<<"}\n";
      }
      lastAudit=now;
    }
    return false;
  }
  mutable std::mutex mutex;
  QString navText;QJsonObject nav;
  std::atomic_bool visualDirty{true};
  std::atomic_bool motionFlag{true},routeFlag{true},trailFlag{true},lidarFlag{true},mapFlag{false},waypointFlag{true};
  Layer motion,routeLine,routeDots,trail,lidar,map,waypoint,echo,goal;
  bool screenshotSaved{false},finalScreenshotSaved{false};
  int displayedSequence{0};unsigned long frames{0};
  std::chrono::steady_clock::time_point lastAudit{};
};
GZ_ADD_PLUGIN(EchoMissionView,gz::gui::Plugin)
#include "MissionView.moc"
