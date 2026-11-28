#include <contour/fusion.hpp>
#include <contour/platform/names.hpp>
#include <QCoreApplication>
#include <QCommandLineParser>
#include <QDir>
#include <QElapsedTimer>
#include <QJsonDocument>
#include <QLocalSocket>
#include <QLockFile>
#include <QProcess>
#include <QThread>
#include <iostream>

int main(int argc,char **argv) {
  QCoreApplication app(argc,argv);QCommandLineParser p;p.addHelpOption();
  for(const auto name:{"data","id"})p.addOption(QCommandLineOption(name,name,"value"));
  p.addOption(QCommandLineOption("no-launch","Require an already open console"));p.process(app);
  try {
    const auto data=p.isSet("data")?QDir(p.value("data")).absolutePath():QCoreApplication::applicationDirPath()+"/data";
    const auto id=p.value("id");contour::fusion::read_job(data,id);
    QLockFile launchLock(QDir(data).filePath("fusion-launch.lock"));launchLock.setStaleLockTime(0);
    bool launchChecked=false;QElapsedTimer timer;timer.start();QLocalSocket socket;
    while(timer.elapsed()<12000) {
      socket.connectToServer(contour::fusion::endpoint(data));
      if(socket.waitForConnected(200)) {
        socket.write(QJsonDocument(QJsonObject{{"id",id}}).toJson(QJsonDocument::Compact)+'\n');
        socket.waitForBytesWritten(1000);
        QByteArray reply;QElapsedTimer responseTimer;responseTimer.start();
        while(!reply.contains('\n') && responseTimer.elapsed()<5000) {
          if(socket.bytesAvailable()||socket.waitForReadyRead(500))reply+=socket.readAll();
          if(reply.size()>8192)break;
        }
        const auto result=QJsonDocument::fromJson(reply.trimmed()).object();
        if(result.isEmpty())throw std::runtime_error("No transfer acknowledgment. File is saved; use File > From Fusion in ContourCNC.");
        if(!result.value("retry").toBool()) {
          std::cout<<result.value("message").toString().toUtf8().constData()<<std::endl;
          return result.value("ok").toBool()?0:1;
        }
      }
      socket.abort();
      if(!launchChecked && !p.isSet("no-launch") && launchLock.tryLock(0)) {
        launchChecked=true;
        // A live desktop owns this lock. Never spawn another controller GUI as a sender.
        QLockFile lock(contour::fusion::gui_lock(data));lock.setStaleLockTime(0);
        if(lock.tryLock(0)) {
          lock.unlock();
          if(!QProcess::startDetached(QCoreApplication::applicationDirPath()+"/"+contour::platform::executable_file_name("ContourCNC"),{"--data",data}))
            throw std::runtime_error("Cannot open ContourCNC. Open it manually, then resend this transfer.");
        }
      }
      QThread::msleep(100);
    }
    throw std::runtime_error("ContourCNC did not become ready. The posted file is saved; open ContourCNC > File > From Fusion.");
  }catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
}
