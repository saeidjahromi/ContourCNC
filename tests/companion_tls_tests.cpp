#include <contour/companion/tls.hpp>
#include <QCoreApplication>
#include <QFile>
#include <QSslKey>
#include <QSslSocket>
#include <QTemporaryDir>
#include <iostream>
#include <stdexcept>

int main(int argc,char **argv){
  QCoreApplication app(argc,argv);
  auto require=[](bool ok,const char *why){if(!ok)throw std::runtime_error(why);};
  try {
    require(argc==2,"Expected isolated test data directory");
    require(QSslSocket::setActiveBackend("schannel"),"Schannel unavailable");
    QTemporaryDir scratch(QString::fromUtf8(argv[1])+"/tls-XXXXXX");
    require(scratch.isValid(),"Cannot create isolated TLS data");
    QString first,second;
    auto a=contour::companion::local_tls(scratch.path(),"127.0.0.1",first);
    auto b=contour::companion::local_tls(scratch.path(),"127.0.0.1",second);
    require(!a.privateKey().isNull()&&!b.privateKey().isNull(),"Private key missing");
    require(first==second&&first.size()==95,"Cached identity changed");
    require(a.localCertificate()==b.localCertificate(),"Cached certificate changed");
    // Corrupt only this fixture's encrypted cache. Fail closed rather than
    // replacing its identity silently or publishing a different fingerprint.
    QFile corrupt(scratch.path()+"/https-v2-127.0.0.1.dpapi");
    require(corrupt.open(QIODevice::WriteOnly|QIODevice::Truncate),"Cannot corrupt fixture");
    corrupt.write("invalid protected identity");corrupt.close();
    bool rejected=false;try{contour::companion::local_tls(scratch.path(),"127.0.0.1",second);}catch(const std::exception&){rejected=true;}
    require(rejected,"Corrupted cached key accepted or silently replaced");
    std::cout<<"Schannel fresh identity, cached identity and corrupt-cache rejection passed. No hardware.\n";
    return 0;
  }catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}
}
