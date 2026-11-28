#include <contour/companion/host.hpp>
#include <contour/platform/child_process.hpp>
#include <QFileInfo>
#include <QCryptographicHash>
#include <QProcessEnvironment>
#include <QUuid>
#include <cmath>

namespace contour::companion {
using ipc::RemotePermit;
namespace {
std::string uuid(){return QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();}
bool ready(const Json &s) {
  return s.value("connected",false) && s.value("prepared",false) && s.value("armed",false) &&
      s.value("phase",std::string{})=="Ready" && s.value("spindle_rpm",0.)==0 &&
      s.value("fault",std::string{}).empty() && !s.value("toolchange",Json::object()).value("active",false);
}
std::string probe_review(const Json &s){
  auto review=Json{{"settings",s.at("config").at("probe_setup")},{"fixture",s.value("fixture",std::string{})},
                    {"revision",s.at("revision")},{"counts",s.at("counts")}}.dump();
  return QCryptographicHash::hash(QByteArray::fromStdString(review),QCryptographicHash::Sha256).toHex().toStdString();
}
}
Host::Host(ipc::Client &client,std::function<const Json &()> state,
           std::function<Json()> display,QObject *parent)
    :QObject(parent),client_(client),state_(std::move(state)),display_(std::move(display)) {
  server_.setSocketOptions(QLocalServer::UserAccessOption);
  connect(&server_,&QLocalServer::newConnection,this,[this]{
    auto incoming=server_.nextPendingConnection();
    if(socket_){incoming->abort();incoming->deleteLater();return;}
    socket_=incoming;incoming->setReadBufferSize(8192);
    connect(incoming,&QLocalSocket::readyRead,this,&Host::receive);
    connect(incoming,&QLocalSocket::disconnected,this,[this,incoming]{
      if(socket_==incoming){socket_=nullptr;authenticated_=false;revoke();}
      incoming->deleteLater();
    });
  });
  connect(&timer_,&QTimer::timeout,this,&Host::tick);timer_.setInterval(200);
  connect(&process_,&QProcess::finished,this,[this](int,QProcess::ExitStatus){
    timer_.stop();server_.close();revoke();link_.clear();
    const auto error=process_.readAllStandardError().left(1024).trimmed();
    detail_=error.isEmpty()?"Companion off":QString::fromUtf8(error);
    emit changed();
  });
  connect(&process_,&QProcess::errorOccurred,this,[this](QProcess::ProcessError){
    detail_=process_.errorString();timer_.stop();server_.close();revoke();emit changed();
  });
}
Host::~Host(){
  // Console's unique_ptr is already empty during reset/destruction. Do not
  // re-enter its UI slots with a changed() notification while being destroyed.
  disconnect(this,nullptr,nullptr,nullptr);
  stop();if(process_.state()!=QProcess::NotRunning){process_.kill();process_.waitForFinished(1500);}
}
void Host::start(const QString &executable,const QString &resources,const QString &data,
                 const QString &address,quint16 port) {
  if(enabled())return;
  server_.close();
  if(!QFileInfo::exists(executable))throw std::runtime_error("Companion executable is missing from this build");
  endpoint_="ContourCompanion-"+QString::fromStdString(uuid());
  token_=QString::fromStdString(uuid()+uuid());
  pending_.clear();authenticated_=false;link_.clear();detail_="Starting private companion…";
  if(!server_.listen(endpoint_))throw std::runtime_error(server_.errorString().toStdString());
  auto env=QProcessEnvironment::systemEnvironment();env.insert("CONTOUR_COMPANION_SECRET",token_);
  process_.setProcessEnvironment(env);
  process_.setProgram(executable);
  process_.setArguments({"--pipe",endpoint_,"--resources",resources,"--data",data,
                         "--address",address,"--port",QString::number(port)});
  platform::start_without_console_window(process_);
  process_.start();timer_.start();emit changed();
}
void Host::revoke(){
  if(permit_)permit_->cancelled=true;
  browser_.clear();ticket_.clear();expected_=Json::object();alive_at_=0;
}
void Host::stop(){
  revoke();timer_.stop();server_.close();
  if(socket_){socket_->abort();socket_=nullptr;}
  // Closing only this bridge terminates the web gateway. Never close motion IPC.
  if(process_.state()!=QProcess::NotRunning)process_.terminate();
  link_.clear();detail_="Companion off";emit changed();
}
void Host::send(const Json &j){
  if(!socket_ || !authenticated_ || socket_->bytesToWrite()>131072)return;
  socket_->write(QByteArray::fromStdString(j.dump())+'\n');
}
void Host::receive(){
  if(!socket_)return;
  pending_+=socket_->readAll();
  if(pending_.size()>8192){socket_->abort();return;}
  int count=0;
  while(pending_.contains('\n') && ++count<=16){
    auto pos=pending_.indexOf('\n');auto line=pending_.left(pos);pending_.remove(0,pos+1);
    try{
      auto j=Json::parse(line.toStdString());
      if(!authenticated_){
        if(j.value("type",std::string{})!="hello" || j.value("token",std::string{})!=token_.toStdString())throw std::runtime_error("Invalid bridge authentication");
        authenticated_=true;continue;
      }
      if(j.value("type",std::string{})=="listening"){
        link_=QString::fromStdString(j.at("url").get<std::string>())+"#"+token_;
        detail_="Ready · "+QString::fromStdString(j.value("fingerprint",std::string{}));emit changed();continue;
      }
      auto reply=request(j);if(!reply.is_null())send(reply);
    }catch(const std::exception &e){send({{"type","error"},{"message",e.what()}});}
  }
}
Json Host::request(const Json &j){
  const auto type=j.value("type",std::string{});
  if(type=="browser_open"){
    revoke();browser_=j.at("browser").get<std::string>();last_sequence_=0;
    last_request_=last_reply_=Json();alive_at_=RemotePermit::now();
    geometry_version_.clear();
    return {{"type","paired"},{"browser",browser_}};
  }
  if(type=="browser_closed"){revoke();return nullptr;}
  if(browser_.empty() || j.value("browser",std::string{})!=browser_)
    throw std::runtime_error("Pair the iPad with the current Companion session");
  if(type=="alive"){
    alive_at_=RemotePermit::now();
    if(permit_ && !permit_->cancelled)permit_->expires_ms=alive_at_+2000;
    return nullptr;
  }
  if(type!="command")throw std::runtime_error("Unsupported companion message");
  const auto seq=j.at("seq").get<std::string>();
  std::uint64_t n{};size_t used{};
  try{n=std::stoull(seq,&used);}catch(...){throw std::runtime_error("Invalid request number");}
  if(used!=seq.size() || !n || seq.size()>16)throw std::runtime_error("Invalid request number");
  if(n==last_sequence_ && j==last_request_)return last_reply_;
  if(n<=last_sequence_)throw std::runtime_error("Old request ignored; movement is never replayed");
  last_sequence_=n;last_request_=j;
  last_reply_={{"type","receipt"},{"seq",seq},{"status","Rejected"}};
  try{
    const auto action=j.value("action",std::string{});
    if(action=="reset"){
      if(permit_)permit_->cancelled=true;
      ticket_.clear();
      auto id=client_.remote_stop();
      last_reply_["command"]=std::to_string(id);last_reply_["status"]="Sent";
      last_reply_["message"]="Stop and disable requested; waiting for PC confirmation";
    }else{
      if(action!="jog" && action!="probe")throw std::runtime_error("Only step jog, probing and one-way Reset are available");
      if(active_command_)throw std::runtime_error("Wait for the current step or probe to finish");
      if(RemotePermit::now()-alive_at_>1500 || RemotePermit::now()>ticket_expiry_ ||
          ticket_.empty() || j.value("ticket",std::string{})!=ticket_)
        throw std::runtime_error("Position review expired; wait for a fresh display and tap again");
      const auto s=state_();
      if(!ready(s))throw std::runtime_error("Enable the idle machine on the PC with spindle OFF");
      Json command;
      if(action=="jog"){
        auto axis=j.value("axis",std::string{});
        if(axis!="X+" && axis!="X-" && axis!="Y+" && axis!="Y-" && axis!="Z+" && axis!="Z-")throw std::runtime_error("Choose one axis");
        double step=j.at("step").get<double>(),feed=j.at("feed").get<double>();
        if(!std::isfinite(step) || step<.01 || step>10 || !std::isfinite(feed) || feed<1 || feed>1000)
          throw std::runtime_error("Remote step: 0.01–10 mm; feed: 1–1,000 mm/min");
        domain::Vec3 vector{};vector[axis[0]=='X'?0:axis[0]=='Y'?1:2]=axis[1]=='+'?1.:-1.;
        command={{"action","jog"},{"vector",vector},{"step",step},{"feed",feed},{"input_generation",n}};
      }else{
        if(!j.value("confirmed",false))throw std::runtime_error("Confirm plate, tool clearance and physical E-stop readiness");
        if(j.value("review",std::string{})!=probe_review(s))throw std::runtime_error("Probe settings or position changed; reopen the probe review");
        auto setup=s.at("config").at("probe_setup");
        if(!setup.contains("plate_thickness") || setup.at("plate_thickness").is_null())
          throw std::runtime_error("Save measured plate thickness in PC Probe settings first");
        // Preserve the commissioned sequence; it performs its own physical contact checks.
        command={{"action","probe"},{"settings",setup},{"expected_revision",s.at("revision")}};
      }
      auto permit=std::make_shared<RemotePermit>();permit->probe=action=="probe";
      permit->expires_ms=RemotePermit::now()+1500;
      auto id=client_.remote_command(std::move(command),expected_,permit);
      permit_=permit;active_command_=id;ticket_.clear();
      outcome_={{"status","Sent"},{"action",action},{"message","Waiting for PC acknowledgement"}};
      last_reply_["status"]="Sent";last_reply_["command"]=std::to_string(id);
      last_reply_["message"]="Request sent once; waiting for completion";
    }
  }catch(const std::exception &e){last_reply_["message"]=e.what();}
  return last_reply_;
}
void Host::result(const Json &e){
  if(e.value("kind",std::string{})!="result")return;
  auto id=e.value("command",0ull);
  const auto &b=e.at("body");
  if(id==active_command_){
    outcome_={{"status",b.value("status",std::string{})},{"action",b.value("action",std::string{})},
              {"message",b.value("message",std::string{})}};
    if(b.value("status",std::string{})!="Accepted"){
      active_command_=0;permit_.reset();ticket_.clear();
    }
    send({{"type","outcome"},{"body",outcome_}});
  }
  if(b.value("action",std::string{})=="stop")send({{"type","stop_result"},{"body",b}});
}
Json Host::projection() {
  const auto &s=state_();Json p=Json::object();
  for(const auto *key:{"phase","connected","prepared","armed","air_run","message","fault", "machine","work",
      "fixture","feed_programmed","feed_effective","feed_override","spindle_rpm","line", "run_timing","progress","probe","stop_confirmed"})
    if(s.contains(key))p[key]=s.at(key);
  p["display"]=display_();p["outcome"]=outcome_;p["busy"]=active_command_!=0;
  p["can_position"]=ready(s) && !active_command_ && !p["display"].value("stale",true);
  if(s.contains("config") && s.contains("counts") && s.contains("revision")){
    p["probe_settings"]=s.at("config").value("probe_setup",Json::object());p["probe_review"]=probe_review(s);
  }
  if(p.value("can_position",false)){
    Json expected;
    for(auto key:{"boot","generation","operation","revision","counts"})if(s.contains(key))expected[key]=s.at(key);
    if(expected!=expected_ || ticket_.empty() || RemotePermit::now()>ticket_expiry_){
      expected_=std::move(expected);ticket_=uuid();ticket_expiry_=RemotePermit::now()+3000;
    }
    p["ticket"]=ticket_;
  }else ticket_.clear();
  return p;
}
void Host::tick(){
  if(!authenticated_ || browser_.empty())return;
  if(RemotePermit::now()-alive_at_>2000){revoke();send({{"type","expired"}});return;}
  auto p=projection();
  auto &display=p["display"];
  if(display.contains("geometry")){
    auto version=display.value("geometry_version",std::string{});
    if(version!=geometry_version_){send({{"type","geometry"},{"body",display["geometry"]}});geometry_version_=version;}
    display.erase("geometry");
  }
  send({{"type","state"},{"body",p}});
}
} // namespace contour::companion
