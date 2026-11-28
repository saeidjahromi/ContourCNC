#include <contour/companion/tls.hpp>
#include <contour/platform/scheduling.hpp>
#include <nlohmann/json.hpp>
#include <QCoreApplication>
#include <QCommandLineParser>
#include <QElapsedTimer>
#include <QFile>
#include <QHttpServer>
#include <QHttpHeaders>
#include <QLocalSocket>
#include <QPointer>
#include <QSslServer>
#include <QWebSocket>
#include <QTimer>
#include <QUuid>
#include <iostream>
using Json=nlohmann::json;
int main(int argc,char **argv){
  QCoreApplication app(argc,argv);
  contour::platform::set_current_process_priority(contour::platform::ProcessPriority::below_normal);
  QCommandLineParser args;args.addHelpOption();
  for(auto key:{"pipe","resources","data","address","port"})args.addOption({QStringList(key),key,"value"});args.process(app);
  try {
    const auto token=qEnvironmentVariable("CONTOUR_COMPANION_SECRET");qunsetenv("CONTOUR_COMPANION_SECRET");
    if(token.size()<64)throw std::runtime_error("Companion must be started from ContourCNC");
    if(!QSslSocket::setActiveBackend("schannel"))throw std::runtime_error("The Windows TLS backend is missing from this package");
    QLocalSocket pipe;pipe.setReadBufferSize(262144);pipe.connectToServer(args.value("pipe"));
    if(!pipe.waitForConnected(1500))throw std::runtime_error("Desktop companion bridge is unavailable");
    auto forward=[&](const Json &j){if(pipe.bytesToWrite()>8192){pipe.abort();return;}
      pipe.write(QByteArray::fromStdString(j.dump())+'\n');};
    forward({{"type","hello"},{"token",token.toStdString()}});
    QObject::connect(&pipe,&QLocalSocket::disconnected,&app,&QCoreApplication::quit);
    int activeSockets=0;
    QList<QPointer<QSslSocket>> tlsSockets;
    QPointer<QWebSocket> browser;bool paired=false;std::string browserId;
    QByteArray cached="{}",pending;QElapsedTimer desktopAge,rate,alive;rate.start();
    int requests=0;bool desktopDead=false;
    // bind() reparents its listener. Destroy the stack listener before its HTTP
    // owner, and disconnect captured-state callbacks before either tears down.
    QHttpServer http;QSslServer listener;QObject callbacks;
    QString fingerprint;
    listener.setSslConfiguration(contour::companion::local_tls(args.value("data")+"/companion",args.value("address"),fingerprint));
    listener.setHandshakeTimeout(2500);listener.setMaxPendingConnections(8);
    QObject::connect(&listener,&QSslServer::startedEncryptionHandshake,&callbacks,[&](QSslSocket *socket){
      tlsSockets.erase(std::remove_if(tlsSockets.begin(),tlsSockets.end(),[](const auto &p){return p.isNull();}),tlsSockets.end());
      tlsSockets.push_back(socket);
      if(++activeSockets>8){socket->abort();}
      QObject::connect(socket,&QObject::destroyed,&callbacks,[&]{--activeSockets;});
      socket->setReadBufferSize(16384);
      auto count=std::make_shared<qint64>(0);
      // Runs before HTTP parser slots. Bound HTTP input before upgrade;
      // authenticated WebSockets have per-frame and rate limits below, so a
      // long monitoring session does not hit a cumulative-byte disconnect.
      QObject::connect(socket,&QSslSocket::readyRead,socket,[socket,count]{
        if(!socket->property("companionWebSocket").toBool()){
          *count+=socket->bytesAvailable();if(*count>1024*1024)socket->abort();
        }
      });
      QTimer::singleShot(2500,socket,[socket]{if(!socket->property("companionWebSocket").toBool())socket->disconnectFromHost();});
    });
    if(!listener.listen(QHostAddress(args.value("address")),args.value("port").toUShort()) || !http.bind(&listener))
      throw std::runtime_error("Cannot open companion HTTPS port; check the selected PC address and port");
    const auto origin="https://"+args.value("address")+":"+QString::number(listener.serverPort());
    const auto expectedHost=args.value("address")+":"+QString::number(listener.serverPort());
    auto limited=[&]{if(rate.elapsed()>1000){rate.restart();requests=0;}return ++requests>30;};
    auto closeBrowser=[&]{if(browser)browser->close();};
    auto send=[&](const QByteArray &message){
      if(!browser || !paired)return;
      // A single bounded preview can exceed 16 KiB. Allow that initial frame
      // plus the following status without treating a healthy reader as stalled.
      if(message.size()>65536 || browser->bytesToWrite()>65536){closeBrowser();return;}
      browser->sendTextMessage(QString::fromUtf8(message));
    };
    http.addAfterRequestHandler(&app,[](const QHttpServerRequest &,QHttpServerResponse &response){
      auto h=response.headers();h.append("Cache-Control","no-store");h.append("X-Content-Type-Options","nosniff");
      h.append("Referrer-Policy","no-referrer");h.append("X-Frame-Options","DENY");
      h.append("Content-Security-Policy","default-src 'self'; connect-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; frame-ancestors 'none'; base-uri 'none'; form-action 'none'");response.setHeaders(h);
    });
    for(auto entry: {std::pair{"/","index.html"}, {"/app.js","app.js"}, {"/style.css","style.css"}}){
      QFile file(args.value("resources")+"/companion/"+entry.second);
      if(!file.open(QIODevice::ReadOnly))throw std::runtime_error("Companion web resources are missing");
      auto bytes=file.readAll();QByteArray mime=QString(entry.second).endsWith(".js")?"text/javascript":QString(entry.second).endsWith(".css")?"text/css":"text/html";
      http.route(entry.first,QHttpServerRequest::Method::Get,[&,bytes,mime](const QHttpServerRequest &req){
        if(limited() || req.value("host")!=expectedHost.toUtf8())return QHttpServerResponse(QHttpServerResponder::StatusCode::Forbidden);
        return QHttpServerResponse(mime,bytes);
      });
    }
    http.addWebSocketUpgradeVerifier(&app,[&](const QHttpServerRequest &request){
      if(browser || limited() || request.url().path()!="/live" || request.value("host")!=expectedHost.toUtf8() ||
          request.value("origin")!=origin.toUtf8())return QHttpServerWebSocketUpgradeResponse::deny();
      return QHttpServerWebSocketUpgradeResponse::accept();
    });
    QObject::connect(&http,&QHttpServer::newWebSocketConnection,&callbacks,[&]{
      auto next=http.nextPendingWebSocketConnection();if(!next)return;
      if(browser){next->close();return;}
      auto ws=next.release();ws->setParent(&http);browser=ws;paired=false;
      ws->setMaxAllowedIncomingFrameSize(2048);ws->setMaxAllowedIncomingMessageSize(2048);ws->setReadBufferSize(4096);
      // The HTTP parser owns the underlying socket. Mark it so only established
      // WebSockets survive the short HTTP header/body timeout.
      for(const auto &socket:tlsSockets)if(socket && socket->peerPort()==ws->peerPort())socket->setProperty("companionWebSocket",true);
      QTimer::singleShot(2500,ws,[&,ws]{if(browser==ws && !paired)ws->close();});
      QObject::connect(ws,&QWebSocket::disconnected,&callbacks,[&,ws]{
        if(browser==ws){if(paired)forward({{"type","browser_closed"}});browser=nullptr;paired=false;}
        ws->deleteLater();
      });
      QObject::connect(ws,&QWebSocket::binaryMessageReceived,ws,[ws]{ws->close();});
      QObject::connect(ws,&QWebSocket::textMessageReceived,&callbacks,[&,ws](const QString &text){
        try{
          if(browser!=ws || limited() || text.size()>2048){ws->close();return;}
          auto j=Json::parse(text.toStdString());auto type=j.value("type",std::string{});
          if(!paired){
            auto supplied=j.value("token",std::string{});auto secret=token.toStdString();unsigned diff=unsigned(supplied.size()^secret.size());
            for(size_t i=0;i<secret.size();++i)diff|=unsigned(secret[i]^(i<supplied.size()?supplied[i]:0));
            if(type!="auth" || diff){ws->close();return;}
            paired=true;alive.start();browserId=QUuid::createUuid().toString(QUuid::WithoutBraces).toStdString();
            forward({{"type","browser_open"},{"browser",browserId}});return;
          }
          if(type=="leave"){ws->close();return;}
          if(type!="alive" && type!="command"){ws->close();return;}
          if(type=="alive")alive.restart();
          j["browser"]=browserId;forward(j);
        }catch(...){ws->close();}
      });
    });
    QObject::connect(&pipe,&QLocalSocket::readyRead,&callbacks,[&]{
      pending+=pipe.readAll();if(pending.size()>262144){pipe.abort();return;}
      while(pending.contains('\n')){
        auto pos=pending.indexOf('\n');auto line=pending.left(pos);pending.remove(0,pos+1);
        try{
          auto j=Json::parse(line.toStdString());
          if(j.value("type",std::string{})=="state"){
            cached=line;desktopAge.restart();desktopDead=false;send(cached);
          }else send(line);
        }catch(...){pipe.abort();return;}
      }
    });
    QTimer health;health.setInterval(250);
    QObject::connect(&health,&QTimer::timeout,&callbacks,[&]{
      if(browser && paired && alive.elapsed()>2000)closeBrowser();
      if(paired && desktopAge.isValid() && desktopAge.elapsed()>1500 && !desktopDead){
        desktopDead=true;send("{\"type\":\"stale\"}");
      }
    });health.start();
    forward({{"type","listening"},{"url",origin.toStdString()},
             {"fingerprint",("HTTPS certificate SHA-256:\n"+fingerprint.left(47)+"\n"+fingerprint.mid(48)).toStdString()}});
    return app.exec();
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
