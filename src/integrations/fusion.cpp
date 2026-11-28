#include <contour/fusion.hpp>
#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QLocalSocket>
#include <QRegularExpression>
#include <QTimer>
#include <stdexcept>

namespace contour::fusion {
namespace {
void require(bool ok, const char *message) { if (!ok) throw std::runtime_error(message); }
QString normalized(const QString &data) {
  QDir().mkpath(data);
  return QDir::fromNativeSeparators(QFileInfo(data).canonicalFilePath()).toCaseFolded();
}
bool valid_id(const QString &id) {
  static const QRegularExpression re("^[0-9a-f]{32}$");
  return re.match(id).hasMatch();
}
QString field(const QJsonObject &o, const char *key, int max = 256) {
  const auto v=o.value(key);
  require(v.isString() && !v.toString().isEmpty() && v.toString().size()<=max,
          "Missing or oversized Fusion transfer field");
  auto s=v.toString();
  for(auto c:s) require(!c.isNull() && (c.unicode()>=32),"Invalid Fusion transfer text");
  return s;
}
}
QString endpoint(const QString &data) {
  return "ContourCNC.Fusion." + QCryptographicHash::hash(normalized(data).toUtf8(), QCryptographicHash::Sha256).toHex();
}
QString gui_lock(const QString &data) {return QDir(data).filePath("console.lock");}
Job read_job(const QString &data,const QString &id) {
  require(valid_id(id),"Invalid Fusion transfer ID");
  const QDir root(QDir(data).filePath("fusion-inbox"));
  const QFileInfo dir(root.filePath(id));
  const QString expected=QDir::cleanPath(root.absoluteFilePath(id));
  require(dir.isDir() && !dir.isSymLink() && dir.canonicalFilePath().compare(expected,Qt::CaseInsensitive)==0,
          "Fusion transfer folder is missing or redirected");
  const QFileInfo manifest(QDir(dir.filePath()).filePath("manifest.json"));
  require(!manifest.isSymLink() && manifest.size()>0 && manifest.size()<=65536,
          "Invalid Fusion manifest size or link");
  QFile f(manifest.filePath());require(f.open(QIODevice::ReadOnly),"Cannot read Fusion manifest");
  auto doc=QJsonDocument::fromJson(f.read(65537));
  require(doc.isObject(),"Invalid Fusion manifest JSON");
  auto o=doc.object();
  require(o.value("schema").toInt()==1 && o.value("id").toString()==id,"Unsupported Fusion manifest");
  const auto filename=field(o,"file");
  require(filename!="." && filename!=".." && !filename.contains('/') && !filename.contains('\\') && !filename.contains(':'),
          "Fusion file must be inside its transfer folder");
  const QFileInfo gcode(QDir(dir.filePath()).filePath(filename));
  require(gcode.isFile() && !gcode.isSymLink() && gcode.size()>0 && gcode.size()<=32*1024*1024,
          "Fusion G-code missing, linked, empty or exceeds 32 MiB");
  require(gcode.canonicalPath().compare(dir.canonicalFilePath(),Qt::CaseInsensitive)==0,"Fusion file is redirected");
  auto hash=field(o,"sha256",64);
  require(QRegularExpression("^[0-9a-f]{64}$").match(hash).hasMatch(),"Invalid Fusion checksum");
  return {id,gcode.absoluteFilePath(),hash,field(o,"document"),field(o,"program"),field(o,"post"),field(o,"created"),o};
}
QStringList jobs(const QString &data) {
  QStringList result;
  const QDir root(QDir(data).filePath("fusion-inbox"));
  for(const auto &f:root.entryInfoList(QDir::Dirs|QDir::NoDotAndDotDot,QDir::Time))
    if(valid_id(f.fileName()) && QFileInfo::exists(QDir(f.filePath()).filePath("manifest.json"))) {
      result.append(f.fileName());if(result.size()>=200)break;
    }
  return result;
}
Receiver::Receiver(const QString &data,std::function<QJsonObject(const QString &)> receive,QObject *parent):QObject(parent) {
  server_.setSocketOptions(QLocalServer::UserAccessOption);
  server_.setMaxPendingConnections(2);
  connect(&server_,&QLocalServer::newConnection,this,[this,receive] {
    while(auto *s=server_.nextPendingConnection()) {
      if(clients_>=2){s->abort();s->deleteLater();continue;}
      ++clients_;s->setReadBufferSize(1024);
      connect(s,&QLocalSocket::disconnected,this,[this,s]{--clients_;s->deleteLater();});
      QTimer::singleShot(2000,s,[s]{s->abort();});
      connect(s,&QLocalSocket::readyRead,this,[s,receive] {
        if(s->property("handled").toBool())return;
        auto bytes=s->property("input").toByteArray()+s->readAll();
        if(bytes.size()>512){s->abort();return;}
        s->setProperty("input",bytes);
        if(!bytes.contains('\n'))return;
        s->setProperty("handled",true);
        QJsonObject reply;
        try {
          const auto request=QJsonDocument::fromJson(bytes.trimmed());
          require(request.isObject(),"Invalid Fusion request");
          reply=receive(request.object().value("id").toString());
        } catch(const std::exception &e){reply={{"ok",false},{"message",QString::fromUtf8(e.what())}};}
        s->write(QJsonDocument(reply).toJson(QJsonDocument::Compact)+'\n');
        s->disconnectFromServer();
      });
    }
  });
  require(server_.listen(endpoint(data)),"ContourCNC is already open for this profile (Fusion receiver busy)");
}
}
