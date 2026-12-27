// Fixed-camera projection for software-only Gazebo guests.
// No OpenGL scene is needed for this view. All geometry and both poses
// come from the same recorded navigation interval as the orbit view.
#include <QQuickPaintedItem>
#include <QPainter>
#include <QPainterPath>
#include <QRadialGradient>
#include <QLinearGradient>
#include <QImage>
#include <QTimer>
#include <functional>
#include <utility>

class FixedView final : public QQuickPaintedItem {
public:
    FixedView(QQuickItem *parent, const Rows &data, const Json &model, QString location)
       : QQuickPaintedItem(parent), rooms(data), dims(model), folder(std::move(location)) {
        setParent(parent);
        setZ(100.);
        setOpaquePainting(true);
        setAntialiasing(true);
        fit();
        connect(parent,&QQuickItem::widthChanged,this,[this]{fit();});
        connect(parent,&QQuickItem::heightChanged,this,[this]{fit();});
    }

    void fit() {
        setWidth(parentItem()->width());
        setHeight(parentItem()->height()-48.);
        setY(48.);
        if (height()>1 && width()>1) update();
    }

    void paint(QPainter *p) override {
        if (width() < 2 || height() < 2) return;
        const int index=(cycle-1)%rooms.size();
        const Json room=rooms.at(index).toObject();
        const Rows frames=room["frames"].toArray();
        const Rows pair=frames.at(frame).toArray();
        const bool last=frame+1==frames.size();
        if (index!=cache || layer.size()!=QSize(int(width()),int(height()))) {
            layer=QImage(int(width()),int(height()),QImage::Format_RGB32);
            layer.fill(QColor("#091727"));
            QPainter art(&layer);
            setup(art);
            for (int j=0;j<2;j++) {
                floor(art,j);
                target(art,j,room["goal"].toArray());
                for (const auto &obstacle : room["obstacles"].toArray())
                    post(art,j,obstacle.toArray());
            }
            cache=index;
            trail=-1;
        }
        if (trail<frame) {
            QPainter art(&layer);
            setup(art);
            for (int i=trail+1;i<=frame;i++) {
                for (int j=0;j<2;j++) {
                    const auto row=frames.at(i).toArray().at(j).toArray();
                    if (!row.at(3).toBool()) continue;
                    art.setPen(Qt::NoPen);
                    art.setBrush(colour(j));
                    art.drawEllipse(project(j,row[0].toDouble(),row[1].toDouble(),.052),3.,3.);
                }
            }
            trail=frame;
        }
        p->save();
        p->drawImage(0,0,layer);
        setup(*p);
        for (int j=0;j<2;j++) {
            const auto row=pair.at(j).toArray();
            drone(*p,j,row[0].toDouble(),row[1].toDouble(),row[2].toDouble());
        }
        p->restore();
        // Consume exactly one measured pair per paint request. Only this
        // signal advances time. A slow GUI cannot accumulate stale updates.
        if (waiting) return;
        waiting=true;
        QMetaObject::invokeMethod(this,[this,last] {present(last);},Qt::QueuedConnection);
    }

    std::function<void(const QVariantMap &)> caption;

    // Set the label on the GUI thread before the corresponding paint.
    void requestFrame() {
        const int i=(cycle-1)%rooms.size();
        const auto row=rooms.at(i).toObject();
        const auto frames=row["frames"].toArray();
        const auto pair=frames.at(frame).toArray();
        hud["scene"]=row["title"].toString();
        hud["cycle"]=cycle;
        hud["step"]=frame;
        hud["clock"]=std::min(frame*.16,number(row,"duration"));
        hud["number"]=i+1;
        hud["count"]=rooms.size();
        hud["progress"]=double(frame)/(frames.size()-1);
        hud["mode"]="Top view";
        for (int j=0;j<2;j++) {
            const auto a=pair.at(j).toArray();
            QString key=j?"right":"left";
            hud[key+"Done"]=a.at(4).toBool();
            hud[key+"Outcome"]=row["outcomes"].toArray().at(j).toString();
            hud[key+"Time"]=a.at(5).toDouble();
            hud[key+"Gap"]=a.at(6).toDouble();
            hud[key+"X"]=a[0].toDouble();
            hud[key+"Y"]=a[1].toDouble();
            hud[key+"Z"]=a[2].toDouble();
        }
        if (caption) caption(hud);
        update();
    }

private:
    void present(bool last) {
        int i=(cycle-1)%rooms.size();
        const auto row=rooms.at(i).toObject();
        const auto frames=row["frames"].toArray();
        const auto pair=frames.at(frame).toArray();
        if (!frame) {start=Clock::now();shown=Rows();}
        if (cycle<=2*rooms.size()) {
            // A bounded receipt for the first two complete rotations only.
            shown.append(Rows{frame,pair.at(0),pair.at(1)});
            if (last) {
                QSaveFile out(folder+QString("/shown-%1.json").arg(cycle));
                const auto output=QJsonDocument(shown).toJson(QJsonDocument::Compact);
                if (!out.open(QFile::WriteOnly) || out.write(output)!=output.size() || !out.commit()) {
                    std::cerr<<"Cannot save the replay verification log"<<std::endl;
                    return;
                }
            }
        }
        if (frame%4==0 || last) {
            QSaveFile file(folder+"/visible.json");
            const auto bytes=QJsonDocument(QJsonObject::fromVariantMap(hud)).toJson(QJsonDocument::Compact);
            if (!file.open(QFile::WriteOnly) || file.write(bytes)!=bytes.size() || !file.commit()) {
                std::cerr<<"Cannot confirm fixed-view playback"<<std::endl;
                return;
            }
        }
        auto label=row["id"].toString().toStdString();
        if (!frame)
            std::cout<<"Replay "<<cycle<<" "<<label<<" qingyun2 APF left, PPO right"<<std::endl;
        if (last) {
            auto outcomes=row["outcomes"].toArray();
            const auto elapsed=std::chrono::duration<double>(Clock::now()-start).count();
            std::cout<<"Completed "<<cycle<<" "<<label<<" frames "<<frames.size()<<" outcomes "
                     <<outcomes.at(0).toString().toStdString()<<" "
                     <<outcomes.at(1).toString().toStdString()
                     <<" elapsed "<<elapsed<<" s, top view"<<std::endl;
        }
        const int delay=last?1600:std::max(5,int(160.*(frame+1)-
            std::chrono::duration<double,std::milli>(Clock::now()-start).count()));
        QTimer::singleShot(delay,this,[this,last]{
            if (last) {cycle++;frame=0;} else frame++;
            waiting=false;
            requestFrame();
        });
    }

    QColor colour(int j) const {return QColor(j?"#29e0e8":"#ff71b4");}
    void setup(QPainter &p) {
        p.setRenderHint(QPainter::Antialiasing);
        const double scale=std::min(width()/1700.,height()/900.);
        p.translate(width()*.5,height()*.5);
        p.scale(scale,scale);
        p.translate(-850.,-450.);
    }
    QPointF project(int j,double x,double y,double z=0.) const {
        // Orthographic plan view. Height is reported in the status bar.
        Q_UNUSED(z);
        return QPointF((j?1265.:435.)+59.*x,442.-59.*y);
    }
    void line(QPainter &p,QPointF a,QPointF b,QColor c,double weight) {
        p.setPen(QPen(c,weight,Qt::SolidLine,Qt::RoundCap));
        p.drawLine(a,b);
    }
    void floor(QPainter &p,int j) {
        auto xy=[this,j](double x,double y,double z=0.){return project(j,x,y,z);};
        QPolygonF board;
        board<<xy(-6,-6)<<xy(6,-6)<<xy(6,6)<<xy(-6,6);
        QLinearGradient bg(0.,120.,0.,750.);
        bg.setColorAt(0,QColor("#173147"));
        bg.setColorAt(1,QColor("#1d3c53"));
        p.setBrush(bg);
        p.setPen(QPen(QColor("#4f728b"),2));
        p.drawPolygon(board);
        for (int d=-5;d<=5;d++) {
            line(p,xy(d,-6),xy(d,6),QColor("#2a4a61"),1.);
            line(p,xy(-6,d),xy(6,d),QColor("#27475e"),1.);
        }
        p.setPen(Qt::NoPen);
        for (double x : {-6.,6.}) {
            line(p,xy(x,-6),xy(x,6),QColor("#8daaBD"),5.);
        }
        line(p,xy(-6,6),xy(6,6),QColor("#8daabd"),5.);
        line(p,xy(-6,-6),xy(6,-6),colour(j),5.);
        for (int d=-5;d<=5;d++)
            line(p,xy(d,-5.92),xy(d,-5.8),QColor("#7d9db4"),2.);
    }
    void target(QPainter &p,int j,const Rows &goal) {
        auto q=project(j,goal[0].toDouble(),goal[1].toDouble(),.04);
        p.setPen(QPen(QColor("#56eda4"),4));
        p.setBrush(QColor("#184e4b"));
        p.drawEllipse(q,20.65,20.65);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#56eda4"));
        p.drawEllipse(q,6.,6.);
    }
    void post(QPainter &p,int j,const Rows &a) {
        const double x=a[0].toDouble(),y=a[1].toDouble(),r=a[2].toDouble();
        const auto q=project(j,x,y);
        const double w=59.*r;
        QLinearGradient shade(q-QPointF(.52*w,w),q+QPointF(.52*w,w));
        shade.setColorAt(0,QColor("#ffd18a"));
        shade.setColorAt(.55,QColor("#f9a54c"));
        shade.setColorAt(1,QColor("#dc7127"));
        p.setPen(QPen(QColor("#0d2438"),1.8));
        p.setBrush(shade);
        p.drawEllipse(q,w,w);
        p.setPen(QPen(QColor("#ffe2ac"),1.2));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(q,w-3,w-3);
    }
    void drone(QPainter &p,int j,double x,double y,double z) {
        const double base=z+number(dims,"height")*.5;
        const auto centre=project(j,x,y,base);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor(4,14,25,200));
        p.drawEllipse(centre,16.,16.);
        const double arm=number(dims,"span")/std::sqrt(8.);
        const double radius=59.*number(dims,"rotor");
        for (double i:{-arm,arm}) for (double k:{-arm,arm}) {
            auto tip=project(j,x+i,y+k,base+number(dims,"rotorZ"));
            line(p,centre,tip,QColor("#f3fbff"),2.);
            p.setBrush(colour(j));
            p.setPen(QPen(QColor("#092234"),1.3));
            p.drawEllipse(tip,radius,radius);
        }
        p.setBrush(QColor("#e3f6fc"));
        p.setPen(QPen(QColor("#10283e"),1.3));
        p.drawRoundedRect(QRectF(centre.x()-7.,centre.y()-4.2,14.,8.4),2.,2.);
        p.setBrush(QColor("#ffdc78"));
        p.drawEllipse(project(j,x,y,base+number(dims,"laserZ")),2.5,2.);
        p.setBrush(Qt::NoBrush);
        p.setPen(QPen(colour(j),1.4));
        p.drawEllipse(centre,18.,18.);
    }

    QVariantMap hud;
    Rows rooms,shown;
    Json dims;
    QString folder;
    QImage layer;
    int frame=0,cycle=1,trail=-1,cache=-1;
    bool waiting=false;
    Clock::time_point start;
};
