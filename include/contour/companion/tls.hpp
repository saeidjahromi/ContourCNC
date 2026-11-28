#pragma once
#include <QSslConfiguration>
namespace contour::companion {
QSslConfiguration local_tls(const QString &directory,const QString &address,QString &fingerprint);
}
