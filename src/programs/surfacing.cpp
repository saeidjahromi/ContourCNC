#include <contour/surfacing.hpp>
#include <contour/persistence.hpp>
#include <QLockFile>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>

namespace contour::surfacing {
namespace fs = std::filesystem;
namespace {
void need(bool ok, const std::string &message) { if (!ok) throw std::runtime_error(message); }
double cross(Point a, Point b) { return a[0]*b[1]-a[1]*b[0]; }
Point sub(Point a, Point b) { return {a[0]-b[0],a[1]-b[1]}; }
Point add(Point a, Point b) { return {a[0]+b[0],a[1]+b[1]}; }
Point mul(Point a, double s) { return {a[0]*s,a[1]*s}; }
double dot(Point a, Point b) { return a[0]*b[0]+a[1]*b[1]; }
double norm(Point a) { return std::hypot(a[0],a[1]); }
void bounded(double v, double lo, double hi, const char *what) {
  need(std::isfinite(v) && v >= lo && v <= hi, std::string("Check ")+what);
}
void hash_valid(const std::string &hash) {
  need(hash.size()==64 && std::all_of(hash.begin(),hash.end(),[](char c) {
    return (c>='0'&&c<='9')||(c>='a'&&c<='f'); }), "Invalid surfacing file identity");
}
fs::path record_path(const fs::path &data, const std::string &hash) {
  hash_valid(hash); return data/"surfacing"/"jobs"/(hash+".json");
}
std::vector<Point> outline(const Settings &s) {
  need(s.corners.size()==(s.four_corners?4u:2u), s.four_corners?
    "Record all four corners in order around the stock":"Record two opposite corners");
  for(auto p:s.corners) for(auto v:p) bounded(v,-1e6,1e6,"corner coordinates");
  if(!s.four_corners) {
    const auto a=s.corners[0],b=s.corners[1];
    const double x0=std::min(a[0],b[0]), x1=std::max(a[0],b[0]);
    const double y0=std::min(a[1],b[1]), y1=std::max(a[1],b[1]);
    need(x1-x0>=.1&&y1-y0>=.1,"Opposite corners must have different X and Y positions");
    return {{x0,y0},{x1,y0},{x1,y1},{x0,y1}};
  }
  auto p=s.corners; double sign=0.;
  for(unsigned i=0;i<4;++i) {
    const auto a=sub(p[(i+1)%4],p[i]), b=sub(p[(i+2)%4],p[(i+1)%4]);
    need(norm(a)>=.1,"Two corners are too close together");
    const double turn=cross(a,b);
    need(std::abs(turn)>1e-5 && (sign==0. || sign*turn>0.),
      "Record a convex stock outline in order around its edge; corners must not cross");
    sign=turn;
  }
  if(sign<0.) std::reverse(p.begin()+1,p.end());
  return p;
}
void validate(const Settings &s) {
  bounded(s.top,-1e6,1e6,"stock top Z");
  bounded(s.base_depth,0.,1000.,"previous removal");
  bounded(s.removal,.001,1000.,"total removal (mm)");
  bounded(s.stepdown,.001,100.,"maximum depth per layer (mm)");
  bounded(s.diameter,.1,200.,"cutter diameter (mm)");
  bounded(s.stepover_percent,1.,80.,"stepover (1 to 80 percent)");
  bounded(s.feed,1.,100000.,"cutting feed (mm/min)");
  bounded(s.plunge,1.,10000.,"entry feed (mm/min)");
  bounded(s.rpm,1.,100000.,"spindle speed (rpm)");
  bounded(s.clearance,.1,1000.,"clearance above original top (mm)");
  bounded(s.edge_clearance,.1,100.,"extra edge clearance (mm)");
  need(std::ceil(s.removal/s.stepdown-1e-10)<=1000.,"Too many depth layers; increase depth per layer");
}
template<class F> Json mutate(const fs::path &data,const std::string &hash,F change) {
  const auto path=record_path(data,hash);
  QLockFile lock(QString::fromStdWString((path.wstring()+L".lock")));
  need(lock.tryLock(0),"Surfacing history is being saved; try again");
  auto j=load(data,hash);change(j);persistence::durable_json(path,j);return j;
}
}
Json Settings::json() const {
  return {{"corners",corners},{"four_corners",four_corners},{"top",top},{"base_depth",base_depth},
    {"removal",removal},{"stepdown",stepdown},{"diameter",diameter},{"stepover_percent",stepover_percent},
    {"feed",feed},{"plunge",plunge},{"rpm",rpm},{"clearance",clearance},
    {"edge_clearance",edge_clearance},{"along_y",along_y}};
}
Settings Settings::from_json(const Json &j) {
  Settings s;
  s.corners=j.value("corners",std::vector<Point>{});s.four_corners=j.value("four_corners",false);
  s.top=j.value("top",0.);s.base_depth=j.value("base_depth",0.);s.removal=j.value("removal",1.);
  s.stepdown=j.value("stepdown",1.);s.diameter=j.value("diameter",20.);
  s.stepover_percent=j.value("stepover_percent",40.);s.feed=j.value("feed",1200.);
  s.plunge=j.value("plunge",150.);s.rpm=j.value("rpm",18000.);s.clearance=j.value("clearance",5.);
  s.edge_clearance=j.value("edge_clearance",1.);s.along_y=j.value("along_y",false);
  validate(s);return s;
}
Geometry geometry(const Settings &s) {
  validate(s);Geometry g;g.stock=outline(s);
  // Local cutting direction follows the first recorded edge for four corners.
  Point u=s.four_corners?sub(s.corners[1],s.corners[0]):Point{1.,0.};u=mul(u,1./norm(u));
  if(s.along_y)u={-u[1],u[0]};const Point v{-u[1],u[0]};
  std::vector<Point> local;for(auto p:g.stock)local.push_back({dot(p,u),dot(p,v)});
  double lo=1e20,hi=-1e20,lx=1e20,hx=-1e20;
  for(auto p:local){lo=std::min(lo,p[1]);hi=std::max(hi,p[1]);lx=std::min(lx,p[0]);hx=std::max(hx,p[0]);}
  g.width=hx-lx;g.length=hi-lo;
  // Offset the convex stock by cutter radius plus a little air. The first
  // approach is outside the material, including for non-plunging face cutters.
  const double extension=s.diameter/2.+s.edge_clearance;
  std::vector<Point> expanded;
  for(unsigned i=0;i<4;++i) {
    const auto a=local[(i+3)%4],b=local[i],c=local[(i+1)%4];
    auto d1=sub(b,a),d2=sub(c,b);d1=mul(d1,1./norm(d1));d2=mul(d2,1./norm(d2));
    const auto q1=add(b,mul(Point{d1[1],-d1[0]},extension));
    const auto q2=add(b,mul(Point{d2[1],-d2[0]},extension));
    const double den=cross(d1,d2);need(std::abs(den)>.05,"Stock corner is too sharp; check captured positions");
    expanded.push_back(add(q1,mul(d1,cross(sub(q2,q1),d2)/den)));
  }
  lo=1e20;hi=-1e20;for(auto p:expanded){lo=std::min(lo,p[1]);hi=std::max(hi,p[1]);}
  const double spacing=s.diameter*s.stepover_percent/100.;
  const auto intervals=static_cast<unsigned>(std::ceil((hi-lo)/spacing));
  need(intervals>0 && intervals<=5000,"Too many passes; increase cutter diameter or stepover");
  g.layers=static_cast<unsigned>(std::ceil(s.removal/s.stepdown-1e-10));
  need(std::uint64_t(intervals+1)*2*g.layers<100000,"Surfacing job is too large; split the removal into smaller jobs");
  g.minimum={1e20,1e20};g.maximum={-1e20,-1e20};
  for(unsigned row=0;row<=intervals;++row) {
    const double y=lo+(hi-lo)*double(row)/intervals;std::vector<double> xs;
    for(unsigned i=0;i<4;++i) {
      auto a=expanded[i],b=expanded[(i+1)%4];
      if(y<std::min(a[1],b[1])-1e-8 || y>std::max(a[1],b[1])+1e-8)continue;
      if(std::abs(a[1]-b[1])<1e-9){xs.push_back(a[0]);xs.push_back(b[0]);}
      else {const double t=std::clamp((y-a[1])/(b[1]-a[1]),0.,1.);xs.push_back(a[0]+t*(b[0]-a[0]));}
    }
    need(!xs.empty(),"Could not intersect surfacing boundary");
    auto ends=std::minmax_element(xs.begin(),xs.end());
    std::array<double,2> pair{*ends.first,*ends.second};if(row%2)std::swap(pair[0],pair[1]);
    for(double x:pair) {
      const auto p=add(mul(u,x),mul(v,y));g.passes.push_back(p);
      for(int a=0;a<2;++a){g.minimum[a]=std::min(g.minimum[a],p[a]);g.maximum[a]=std::max(g.maximum[a],p[a]);}
    }
  }
  return g;
}
std::string generate(const Settings &s,const MachineConfig &cfg,const std::string &id) {
  cfg.validate();const auto g=geometry(s);
  need(cfg.tool_length_mode=="touch_off","Select touch-off tool mode and set work Z0 with the installed cutter");
  need(std::all_of(cfg.enabled_axes.begin(),cfg.enabled_axes.end(),[](bool x){return x;}),"Surfacing needs X, Y and Z enabled");
  const double safe=s.top+s.clearance, bottom=s.top-s.base_depth-s.removal;
  for(int a=0;a<2;++a) {
    need(g.minimum[a]>=cfg.minimum[a]-1e-6 && g.maximum[a]<=cfg.maximum[a]+1e-6,
      std::string("Surfacing overrun exceeds ")+"XY"[a]+" machine travel; move stock inward or reduce the area");
  }
  need(safe<=cfg.maximum[2]+1e-6 && bottom>=cfg.minimum[2]-1e-6,"Surfacing clearance or final depth exceeds Z machine travel");
  need(s.feed<=std::min(cfg.max_feed[0],cfg.max_feed[1]) && s.plunge<=cfg.max_feed[2],"Surfacing feed exceeds configured motor speed");
  const double maximum=cfg.hardware.value("spindle_max_rpm",18000.);
  need(s.rpm<=maximum,"Spindle RPM exceeds the configured maximum");
  need(!id.empty() && id.find_first_not_of("0123456789abcdefABCDEF-")==std::string::npos,"Invalid surfacing job identifier");
  const auto offset=cfg.get_work_offset();std::ostringstream out;out.imbue(std::locale::classic());
  out<<std::fixed<<std::setprecision(5);
  out<<marker<<id<<")\n(Flat surfacing - coordinates use the saved fixture)\n";
  out<<"(Removal "<<s.removal<<" mm; previous removal "<<s.base_depth<<" mm; cutter "<<s.diameter<<" mm)\n";
  out<<"G21 G90 G17 G94 G40 G49 G80\n"<<cfg.active_fixture<<"\n";
  auto xy=[&](Point p){out<<" X"<<p[0]-offset[0]<<" Y"<<p[1]-offset[1];};
  for(unsigned layer=1;layer<=g.layers;++layer) {
    const double z=s.top-s.base_depth-std::min(s.removal,layer*s.stepdown);
    out<<"(Layer "<<layer<<" of "<<g.layers<<"; machine Z "<<z<<")\n";
    out<<"G0 Z"<<safe-offset[2]<<"\n";
    // Spindle on at the start, as soon as the cutter is clear of the stock it may still be
    // resting on after touch-off, and before any travel. It spins up during the configured wait.
    if(layer==1)out<<"M3 S"<<s.rpm<<"\n";
    out<<"G0";xy(g.passes.front());out<<"\n";
    out<<"G1 Z"<<z-offset[2]<<" F"<<s.plunge<<"\n";
    for(std::size_t i=1;i<g.passes.size();++i){out<<"G1";xy(g.passes[i]);if(i==1)out<<" F"<<s.feed;out<<"\n";}
  }
  out<<"G0 Z"<<safe-offset[2]<<"\nM5\nM30\n";return out.str();
}
Json machine_binding(const MachineConfig &c,bool physical,const Vec3 &reference) {
  return {{"physical",physical},{"device_serial",physical?c.device_serial:0u},
    {"steps_per_mm",c.steps_per_mm},{"direction_mask",c.hardware.value("direction_invert_mask",0u)},
    {"reference",reference}};
}
Json run_binding(const MachineConfig &c,bool physical,const Vec3 &reference) {
  auto j=machine_binding(c,physical,reference);j["fixture"]=c.active_fixture;
  j["offset"]=c.get_work_offset();j["tool_length_mode"]=c.tool_length_mode;
  j["minimum"]=c.minimum;j["maximum"]=c.maximum;return j;
}
std::string binding_error(const Json &saved,const Json &current) {
  if(saved==current)return {};
  return "Surfacing placement changed (Home, controller, work zero or calibration). Reopen Surface stock and generate again.";
}
fs::path source_path(const fs::path &data,const std::string &hash) {
  hash_valid(hash);return data/"surfacing"/"jobs"/(hash+".nc");
}
Json load(const fs::path &data,const std::string &hash) {
  auto j=persistence::read_json(record_path(data,hash),1024*1024);
  need(j.value("schema",0)==1 && j.at("source_hash")==hash && j.value("kind",std::string{})=="contour-surfacing","Invalid surfacing history");
  Settings::from_json(j.at("settings"));return j;
}
Json latest(const fs::path &data) {
  const auto file=data/"surfacing"/"latest.json";if(!fs::exists(file))return Json::object();
  return load(data,persistence::read_json(file,4096).at("source_hash").get<std::string>());
}
std::optional<double> completed_depth(const Json &j,bool physical) {
  if(!j.contains("completed"))return {};
  const auto &e=j.at("completed").at("evidence");
  if(e.value("physical",false)!=physical || (physical && e.value("air_run",true)))return {};
  const auto s=Settings::from_json(j.at("settings"));return s.base_depth+s.removal;
}
Json create(const fs::path &data,const Settings &s,const MachineConfig &cfg,bool physical,
            const Vec3 &reference,const std::string &parent) {
  const auto binding=run_binding(cfg,physical,reference);
  if(s.base_depth>0.) {
    need(!parent.empty(),"Another layer needs a completed surfacing run");
    const auto previous=load(data,parent);const auto done=completed_depth(previous,physical);
    need(done && std::abs(*done-s.base_depth)<1e-6,"The previous surface has not been completed in this machine mode");
    const auto machine=machine_binding(cfg,physical,reference);
    for(const auto &item:machine.items())
      need(previous.at("binding").at(item.key())==item.value(),"Previous surface Home or controller changed; begin a new surface after touch-off");
    const auto before=Settings::from_json(previous.at("settings"));
    need(before.corners==s.corners && before.top==s.top && before.four_corners==s.four_corners && before.diameter==s.diameter,
      "The stock area, top or cutter changed; start a new surfacing setup");
  }
  const auto id=unique_id(),source=generate(s,cfg,id),hash=sha256(source);
  Json j{{"schema",1},{"kind","contour-surfacing"},{"id",id},{"source_hash",hash},
    {"settings",s.json()},{"binding",binding},{"parent",parent},{"created_utc",utc_now()}};
  fs::create_directories(data/"surfacing"/"jobs");
  persistence::durable_bytes(source_path(data,hash),source);
  persistence::durable_json(record_path(data,hash),j);
  persistence::durable_json(data/"surfacing"/"latest.json",{{"source_hash",hash}});return j;
}
Json begin_run(const fs::path &data,const std::string &source,const Json &binding,const Json &evidence) {
  if(source.find(marker)==std::string::npos)return Json::object();
  const auto hash=sha256(source);
  need(fs::exists(record_path(data,hash)),"Surfacing file was changed or its placement record is missing; generate it again in Surface stock");
  return mutate(data,hash,[&](Json &j){
    const auto error=binding_error(j.at("binding"),binding);need(error.empty(),error);
    need(file_sha256(path_to_utf8(source_path(data,hash)))==hash,"Saved surfacing G-code was changed");
    j["last_run"]={{"token",unique_id()},{"status","Running"},{"evidence",evidence},{"started_utc",utc_now()}};
  });
}
Json finish_run(const fs::path &data,const std::string &hash,const std::string &token,bool complete,const Json &evidence) {
  return mutate(data,hash,[&](Json &j){
    auto &r=j.at("last_run");need(r.at("token")==token && r.at("status")=="Running","Surfacing completion identity changed");
    const bool done=complete&&evidence.value("stop_confirmed",false)&&!evidence.value("spindle_interrupted",false)&&r.at("evidence").value("whole_run",false);
    r["status"]=done?"Complete":"Interrupted";r["finished_utc"]=utc_now();r["completion"]=evidence;
    if(done && (!r.at("evidence").value("physical",false)||!r.at("evidence").value("air_run",true)))j["completed"]=r;
  });
}
} // namespace contour::surfacing
