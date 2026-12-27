// Gazebo Sim 8 client-side playback of verified navigation records.
// The client draws the next pose only when its current view can render.
// No flight transport, command publisher, server plugin or marker stream.
#include <gz/gui/Application.hh>
#include <gz/gui/MainWindow.hh>
#include <gz/gui/GuiEvents.hh>
#include <gz/gui/Plugin.hh>
#include <gz/plugin/Register.hh>
#include <functional>
#include <gz/rendering/RenderingIface.hh>
#include <gz/rendering/RenderEngine.hh>
#include <gz/rendering/Scene.hh>
#include <gz/rendering/Material.hh>
#include <gz/rendering/Geometry.hh>
#include <gz/rendering/Visual.hh>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

namespace {
namespace render = gz::rendering;
using Visual = render::VisualPtr;
using Material = render::MaterialPtr;
using Clock = std::chrono::steady_clock;
using Json = QJsonObject;
using Rows = QJsonArray;
const double offsets[] = {-6.45, 6.45};
double number(const Json &j, const char *s) {return j.value(s).toDouble();}
struct Actor {
    Visual body, shadow, goal;
    Material colour;
    std::vector<Visual> trail;
    size_t used = 0;
};
struct Post {Visual body, cap;};
}

#include "FixedView.hh"

class QingyunReplay final : public gz::gui::Plugin {
    Q_OBJECT
public:
    QingyunReplay() = default;

    void LoadConfig(const tinyxml2::XMLElement *) override {
        directory = qEnvironmentVariable("WIA_REPLAY_DIR");
        QFile f(directory + "/frames.json");
        if (!f.open(QFile::ReadOnly)) {
            qWarning() << "Cannot open the verified frame file";
            return;
        }
        const auto input = QJsonDocument::fromJson(f.readAll()).object();
        layouts = input.value("scenes").toArray();
        dims = input.value("dims").toObject();
        pool = input.value("trails").toInt();
        columns = input.value("posts").toInt();
        if ((layouts.size()!=9 && layouts.size()!=6) || pool < 1 || pool > 200 ||
            columns<1 || columns>64 || number(dims,"span")<=0) {
            qWarning() << "Invalid replay geometry";
            return;
        }
        auto main = gz::gui::App()->findChild<gz::gui::MainWindow *>();
        if (!main || !main->QuickWindow()) {
            qWarning() << "Gazebo did not create the main window";
            return;
        }
        auto view = main->QuickWindow();
        const bool fixed=qEnvironmentVariable("WIA_REPLAY_VIEW")=="fixed";
        view->setTitle(fixed ? "Qingyun-2   |   PX4 top view" : "Qingyun-2   |   PX4 3D inspection");
        // Requests are local to this playback directory. Refocus only this window.
        auto raiseTimer=new QTimer(this);
        connect(raiseTimer,&QTimer::timeout,view,[view,request=directory+"/raise.request"]{
            if (!QFile::exists(request) || !QFile::remove(request)) return;
            if (view->visibility()==QWindow::Minimized) view->showNormal();
            view->raise();
            view->requestActivate();
        });
        raiseTimer->start(1200);
        QQmlComponent layer(gz::gui::App()->Engine(), QUrl("qrc:/QingyunReplay/Overlay.qml"));
        if (layer.isError()) { qWarning() << layer.errors(); return; }
        auto item = qobject_cast<QQuickItem *>(layer.create());
        if (!item) { qWarning() << "Replay layer unavailable"; return; }
        item->setParent(view->contentItem());
        item->setParentItem(view->contentItem());
        item->setZ(1000.);
        connect(this, &QingyunReplay::caption, item,
            [item](const QVariantMap &value) { item->setProperty("hud", value); },
            Qt::AutoConnection);
        if (fixed) {
            auto map=new FixedView(view->contentItem(),layouts,dims,directory);
            map->caption=[this](const QVariantMap &v){emit caption(v);};
            map->requestFrame();
        } else {
            main->installEventFilter(this);
        }
        std::cout << "Qingyun replay prepared " << layouts.size()
                  << " pairs, " << columns << " posts and " << pool
                  << " trail points per side" << std::endl;
    }
signals:
    void caption(const QVariantMap &value);

protected:
    bool eventFilter(QObject *target, QEvent *event) override {
        if (event->type()==gz::gui::events::Render::kType && !failed) {
            if (!scene) initialise();
            if (scene && Clock::now()>=next) advance();
        }
        return QObject::eventFilter(target,event);
    }

private:
    Material makeColour(double r,double g,double b,bool flat=true) {
        auto m=scene->CreateMaterial();
        m->SetAmbient(r,g,b);
        m->SetDiffuse(r,g,b);
        m->SetLightingEnabled(!flat);
        if (flat) m->SetEmissive(r,g,b);
        return m;
    }
    Visual shape(const Visual &parent,bool box,const Material &mat,
                 double x,double y,double z,double w,double h,double d) {
        auto v=scene->CreateVisual();
        v->AddGeometry(box ? scene->CreateBox() : scene->CreateCylinder());
        v->SetLocalPosition(x,y,z);
        v->SetLocalScale(w,h,d);
        v->SetMaterial(mat,false);
        parent->AddChild(v);
        return v;
    }
    void initialise() {
        const auto engines=render::loadedEngines();
        if (engines.empty()) return;
        auto engine=render::engine(engines.front());
        if (!engine || !engine->SceneCount()) return;
        auto candidate=engine->SceneByIndex(0);
        if (!candidate || !candidate->IsInitialized() || !candidate->RootVisual()) return;
        scene=candidate;
        auto top=scene->RootVisual();
        const auto dark=makeColour(.025,.075,.12);
        const auto ink=makeColour(.96,.99,1.);
        const auto lidar=makeColour(1.,.78,.2);
        const auto orange=makeColour(.96,.42,.07,false);
        const auto bright=makeColour(1.,.65,.23);
        const auto green=makeColour(.19,.96,.56);
        const auto inner=makeColour(.07,.34,.31);
        const double span=number(dims,"span");
        const double a=span/std::sqrt(8.);
        const double rotor=number(dims,"rotor");
        const double length=number(dims,"length"),width=number(dims,"width");
        const double height=number(dims,"height");
        for (int j=0;j<2;j++) {
            auto &p=craft[j];
            p.colour=j?makeColour(.05,.9,.95):makeColour(1.,.31,.72);
            p.shadow=shape(top,false,dark,0,0,.021,length,width,.014);
            p.goal=shape(top,false,green,0,0,.045,.70,.70,.044);
            shape(p.goal,false,inner,0,0,.6,.54,.54,.44);
            p.body=scene->CreateVisual();
            top->AddChild(p.body);
            shape(p.body,true,p.colour,0,0,0,.226,.146,.134);
            for (double sign : {-1.,1.}) {
                auto bar=shape(p.body,true,ink,0,0,0,span,.022,.022);
                bar->SetLocalRotation(0.,0.,sign*.7853981634);
                shape(p.body,true,p.colour,0,sign*(width-.009)/2.,.04,length,.009,.04);
                shape(p.body,true,p.colour,sign*(length-.009)/2.,0,.04,.009,width,.04);
                shape(p.body,true,ink,0,sign*.109,-height/2.+.009,.29,.016,.018);
                for (double other : {-1.,1.})
                    shape(p.body,false,p.colour,sign*a,other*a,number(dims,"rotorZ"),
                          2.*rotor,2.*rotor,.012);
            }
            auto laser=shape(p.body,false,lidar,0,0,number(dims,"laserZ"),number(dims,"housing"),
                             number(dims,"housing"),number(dims,"housingHeight"));
            laser->SetLocalRotation(0.,number(dims,"pitch"),number(dims,"yaw"));
            for (int k=0;k<pool;k++) {
                auto dot=shape(top,false,p.colour,0,0, 0.,.105,.105,.035);
                dot->SetVisible(false);
                p.trail.push_back(dot);
            }
        }
        for (int i=0;i<2*columns;i++) {
            posts.push_back({shape(top,false,orange,0,0, 0,1.,1.,2.5),
                             shape(top,false,bright,0,0, 0,1.,1.,.012)});
        }
        // The same rendering context owns the floor and both moving vehicles.
        // The rails mark the 12 m room without hiding the front approach.
        scene->SetBackgroundColor(.04,.088,.15,1.);
        scene->SetAmbientLight(.82,.84,.90,1.);
        auto floor=makeColour(.13,.25,.35);
        auto wall=makeColour(.20,.33,.46);
        auto rail=makeColour(.56,.71,.81);
        auto tick=makeColour(.39,.56,.68);
        for (int j=0;j<2;j++) {
            const double x=offsets[j];
            shape(top,true,floor,x,0,-.05,12.32,12.32,.10);
            for (double sign : {-1.,1.}) {
                const double edge=x+6.08*sign;
                shape(top,true,wall,edge,0,.3,.16,12.,.60);
                shape(top,true,rail,edge,0,.62,.16,12.,.04);
            }
            shape(top,true,wall,x,6.08,.30,12.32,.16,.60);
            shape(top,true,rail,x,6.08,.62,12.32,.16,.04);
            shape(top,true,wall,x,-6.08,.08,12.32,.16,.16);
            shape(top,true,craft[j].colour,x,-6.08,.18,12.32,.16,.04);
            for (int i=-5;i<=5;i++) shape(top,true,tick,x+i,-5.55,.035,.045,.19,.03);
        }
        next=Clock::now();
    }
    void reset(const Json &row) {
        const auto parts=row["obstacles"].toArray();
        const auto goal=row["goal"].toArray();
        for (int j=0;j<2;j++) {
            auto &actor=craft[j];
            const auto dx=offsets[j];
            actor.goal->SetLocalPosition(dx+goal.at(0).toDouble(),goal.at(1).toDouble(),.045);
            for (size_t k=0;k<actor.used;k++) actor.trail[k]->SetVisible(false);
            actor.used=0;
            for (int k=0;k<columns;k++) {
                auto &wall=posts[j*columns+k];
                if (k<parts.size()) {
                    const auto item=parts.at(k).toArray();
                    const double x=dx+item.at(0).toDouble(), y=item.at(1).toDouble();
                    const double d=2.*item.at(2).toDouble();
                    wall.body->SetVisible(true);
                    wall.cap->SetVisible(true);
                    wall.body->SetLocalPosition(x,y,1.25);
                    wall.body->SetLocalScale(d,d,2.5);
                    wall.cap->SetLocalPosition(x,y,2.507);
                    wall.cap->SetLocalScale(d,d,.012);
                } else {
                    wall.body->SetVisible(false);
                    wall.cap->SetVisible(false);
                }
            }
        }
        start=Clock::now();
    }
    void advance() {
        int ix=(cycle-1)%layouts.size();
        const auto row=layouts.at(ix).toObject();
        const auto frames=row["frames"].toArray();
        if (!frame) reset(row);
        // Allow at most four skipped poses on slow renderers. Draw every
        // intermediate trail point and always show the actual last pose.
        const int first=frame;
        if (first) {
            const int due=int(std::chrono::duration<double>(Clock::now()-start).count()/.16);
            frame=std::clamp(due,first,std::min(first+4,frames.size()-1));
        }
        const auto sample=frames.at(frame).toArray();
        const bool terminal=(frame+1==frames.size());
        QVariantMap hud;
        hud["mode"]="Orbit";
        hud["scene"]=row["title"].toString();
        hud["number"]=ix+1;
        hud["count"]=layouts.size();
        hud["cycle"]=cycle;
        hud["step"]=frame;
        hud["clock"]=std::min(frame*.16,number(row,"duration"));
        hud["progress"]=double(frame)/(frames.size()-1);
        const auto outcomes=row["outcomes"].toArray();
        for (int j=0;j<2;j++) {
            const auto a=sample.at(j).toArray();
            const double x=a.at(0).toDouble()+offsets[j], y=a.at(1).toDouble();
            const double z=std::max(a.at(2).toDouble(),0.)+number(dims,"height")/2.;
            auto &p=craft[j];
            p.body->SetLocalPosition(x,y,z);
            p.shadow->SetLocalPosition(x,y,.021);
            for (int k=first;k<=frame;k++) {
                auto point=frames.at(k).toArray().at(j).toArray();
                if (!point.at(3).toBool()) continue;
                if (p.used>=p.trail.size()) {stop("Trail capacity exceeded"); return;}
                auto dot=p.trail[p.used++];
                dot->SetVisible(true);
                dot->SetLocalPosition(point.at(0).toDouble()+offsets[j],point.at(1).toDouble(),.088);
            }
            // Compare the local scene graph with both sampled source poses.
            const auto q=p.body->LocalPosition();
            if (std::max({std::abs(q.X()-x),std::abs(q.Y()-y),std::abs(q.Z()-z)}) > .00002) {
                stop("Unexpected pose in the replay scene");
                return;
            }
            QString key=j?"right":"left";
            hud[key+"Done"]=a.at(4).toBool();
            hud[key+"Outcome"]=outcomes.at(j).toString();
            hud[key+"Time"]=a.at(5).toDouble();
            hud[key+"Gap"]=a.at(6).toDouble();
            hud[key+"X"]=q.X()-offsets[j];
            hud[key+"Y"]=q.Y();
            hud[key+"Z"]=q.Z()-number(dims,"height")/2.;
        }
        emit caption(hud);
        painted++;
        // Write at a limited rate. The launcher checks liveness before reusing a GUI.
        if (first!=frame || frame%4==0 || terminal) {
            QSaveFile f(directory+"/visible.json");
            if (!f.open(QFile::WriteOnly)) {stop("Cannot save replay state"); return;}
            const auto bytes=QJsonDocument(QJsonObject::fromVariantMap(hud)).toJson(QJsonDocument::Compact);
            if (f.write(bytes)!=bytes.size() || !f.commit()) {stop("Cannot confirm replay state"); return;}
        }
        const auto key=row["id"].toString().toStdString();
        if (!frame)
            std::cout<<"Replay "<<cycle<<" "<<key<<" qingyun2 APF left, PPO right"<<std::endl;
        if (terminal) {
            const auto elapsed=std::chrono::duration<double>(Clock::now()-start).count();
            std::cout<<"Completed "<<cycle<<" "<<key<<" frames "<<frames.size()<<" outcomes "
                         <<outcomes.at(0).toString().toStdString()<<" "
                         <<outcomes.at(1).toString().toStdString()
                         <<" elapsed "<<elapsed<<" s, rendered "<<painted<<", scene poses verified"<<std::endl;
            frame=0;
            painted=0;
            cycle++;
            next=Clock::now()+std::chrono::milliseconds(1550);
        } else {
            frame++;
            next=std::max(next+std::chrono::milliseconds(160),Clock::now());
        }
    }
    void stop(const char *why) {
        failed=true;
        std::cerr<<"Replay stopped. "<<why<<std::endl;
    }
    bool failed=false;
    QString directory;
    Rows layouts;
    Json dims;
    int columns=0,pool=0,cycle=1,frame=0,painted=0;
    std::array<Actor,2> craft;
    std::vector<Post> posts;
    render::ScenePtr scene;
    Clock::time_point start,next;
};

GZ_ADD_PLUGIN(QingyunReplay, gz::gui::Plugin)
#include "QingyunReplay.moc"
