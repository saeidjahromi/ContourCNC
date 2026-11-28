#include <contour/companion/tls.hpp>
#include <contour/platform/secrets.hpp>
#include <QDir>
#include <QFile>
#include <QSaveFile>
#include <QHostAddress>
#include <QSslKey>
#include <QSslSocket>
#include <QUuid>
#include <windows.h>
#include <wincrypt.h>
#include <ncrypt.h>
#include <stdexcept>

namespace contour::companion {
namespace {
void require(bool ok,const char *what){if(!ok)throw std::runtime_error(what);}
void require_crypto(SECURITY_STATUS result,const char *what){
  if(result!=ERROR_SUCCESS)throw std::runtime_error(std::string(what)+" (Windows 0x"+QString::number(quint32(result),16).toStdString()+")");
}
struct WipeBytes {
  QByteArray &bytes;bool active{true};
  ~WipeBytes(){if(active&&!bytes.isEmpty())SecureZeroMemory(bytes.data(),size_t(bytes.size()));}
};
QByteArray protect(const QByteArray &bytes,bool encrypt){
  QByteArray out;
  require(platform::protect_for_current_user(bytes,encrypt,L"ContourCNC local companion",out),
          "Cannot protect the local HTTPS identity for this Windows user");
  return out;
}
QByteArray create(const QString &address){
  const auto container=("ContourCompanion-"+QUuid::createUuid().toString()).toStdWString();
  struct Cleanup {
    HCRYPTPROV provider{};HCRYPTKEY key{};PCCERT_CONTEXT cert{};HCERTSTORE store{};std::wstring container;
    ~Cleanup(){if(store)CertCloseStore(store,0);if(cert)CertFreeCertificateContext(cert);
      if(key)CryptDestroyKey(key);if(provider)CryptReleaseContext(provider,0);
      HCRYPTPROV unused{};CryptAcquireContextW(&unused,container.c_str(),MS_ENH_RSA_AES_PROV_W,PROV_RSA_AES,CRYPT_DELETEKEYSET|CRYPT_SILENT);}
  } c;c.container=container;
  require(CryptAcquireContextW(&c.provider,container.c_str(),MS_ENH_RSA_AES_PROV_W,PROV_RSA_AES,CRYPT_NEWKEYSET|CRYPT_SILENT),"Cannot create HTTPS signing key");
  require(CryptGenKey(c.provider,AT_KEYEXCHANGE,(2048<<16)|CRYPT_EXPORTABLE,&c.key),"Cannot generate HTTPS key");
  const std::wstring subject=L"CN=ContourCNC Companion";DWORD size{};
  require(CertStrToNameW(X509_ASN_ENCODING,subject.c_str(),CERT_X500_NAME_STR,nullptr,nullptr,&size,nullptr),"Cannot size HTTPS subject");
  QByteArray name(int(size),0);
  require(CertStrToNameW(X509_ASN_ENCODING,subject.c_str(),CERT_X500_NAME_STR,nullptr,reinterpret_cast<BYTE*>(name.data()),&size,nullptr),"Cannot create HTTPS subject");
  CERT_NAME_BLOB blob{size,reinterpret_cast<BYTE*>(name.data())};
  CRYPT_KEY_PROV_INFO info{};info.pwszContainerName=const_cast<wchar_t*>(container.c_str());
  info.pwszProvName=const_cast<wchar_t*>(MS_ENH_RSA_AES_PROV_W);info.dwProvType=PROV_RSA_AES;info.dwKeySpec=AT_KEYEXCHANGE;
  CRYPT_ALGORITHM_IDENTIFIER algorithm{const_cast<char*>(szOID_RSA_SHA256RSA),{}};
  auto ip=QHostAddress(address).toIPv4Address();BYTE ipbytes[]{BYTE(ip>>24),BYTE(ip>>16),BYTE(ip>>8),BYTE(ip)};
  CERT_ALT_NAME_ENTRY entry{};entry.dwAltNameChoice=CERT_ALT_NAME_IP_ADDRESS;entry.IPAddress={4,ipbytes};
  CERT_ALT_NAME_INFO names{1,&entry};DWORD sanSize{};
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_ALTERNATE_NAME,&names,nullptr,&sanSize),"Cannot size certificate address");
  QByteArray san(int(sanSize),0);
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_ALTERNATE_NAME,&names,reinterpret_cast<BYTE*>(san.data()),&sanSize),"Cannot encode certificate address");
  CERT_BASIC_CONSTRAINTS2_INFO ca{TRUE,TRUE,0};DWORD caSize{};
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_BASIC_CONSTRAINTS2,&ca,nullptr,&caSize),"Cannot size local certificate constraints");
  QByteArray caBytes(int(caSize),0);
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_BASIC_CONSTRAINTS2,&ca,reinterpret_cast<BYTE*>(caBytes.data()),&caSize),"Cannot encode local certificate constraints");
  LPSTR purposes[]{const_cast<char*>(szOID_PKIX_KP_SERVER_AUTH)};CERT_ENHKEY_USAGE usage{1,purposes};DWORD ekuSize{};
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_ENHANCED_KEY_USAGE,&usage,nullptr,&ekuSize),"Cannot size TLS server authentication usage");
  QByteArray eku(int(ekuSize),0);
  require(CryptEncodeObject(X509_ASN_ENCODING,X509_ENHANCED_KEY_USAGE,&usage,reinterpret_cast<BYTE*>(eku.data()),&ekuSize),"Cannot encode TLS server authentication usage");
  CERT_EXTENSION exts[]{
    {const_cast<char*>(szOID_SUBJECT_ALT_NAME2),FALSE,{sanSize,reinterpret_cast<BYTE*>(san.data())}},
    {const_cast<char*>(szOID_BASIC_CONSTRAINTS2),TRUE,{caSize,reinterpret_cast<BYTE*>(caBytes.data())}},
    {const_cast<char*>(szOID_ENHANCED_KEY_USAGE),FALSE,{ekuSize,reinterpret_cast<BYTE*>(eku.data())}}};
  CERT_EXTENSIONS extensions{3,exts};SYSTEMTIME end{};GetSystemTime(&end);end.wYear+=1;
  c.cert=CertCreateSelfSignCertificate(c.provider,&blob,0,&info,&algorithm,nullptr,&end,&extensions);
  require(c.cert!=nullptr,"Cannot create local HTTPS certificate");
  c.store=CertOpenStore(CERT_STORE_PROV_MEMORY,0,0,0,nullptr);
  require(c.store && CertAddCertificateContextToStore(c.store,c.cert,CERT_STORE_ADD_ALWAYS,nullptr),"Cannot export HTTPS identity");
  CRYPT_DATA_BLOB pfx{};
  require(PFXExportCertStoreEx(c.store,&pfx,L"ContourLocal",nullptr,EXPORT_PRIVATE_KEYS|REPORT_NOT_ABLE_TO_EXPORT_PRIVATE_KEY),"Cannot size HTTPS identity");
  QByteArray result(int(pfx.cbData),0);WipeBytes wipe{result};pfx.pbData=reinterpret_cast<BYTE*>(result.data());
  require(PFXExportCertStoreEx(c.store,&pfx,L"ContourLocal",nullptr,EXPORT_PRIVATE_KEYS|REPORT_NOT_ABLE_TO_EXPORT_PRIVATE_KEY),"Cannot export HTTPS private key");
  wipe.active=false;return result;
}
std::pair<QSslKey,QSslCertificate> unpack(const QByteArray &pfx){
  // Qt's Schannel backend does not implement importPkcs12. Decode our own
  // DPAPI-protected PFX with Windows, without persisting the imported key or
  // installing anything in a Windows trust store. DER works in Schannel.
  struct Cleanup {
    HCERTSTORE store{};PCCERT_CONTEXT cert{};
    ~Cleanup(){if(cert)CertFreeCertificateContext(cert);if(store)CertCloseStore(store,0);}
  } c;
  CRYPT_DATA_BLOB input{DWORD(pfx.size()),reinterpret_cast<BYTE*>(const_cast<char*>(pfx.data()))};
  c.store=PFXImportCertStore(&input,L"ContourLocal",CRYPT_EXPORTABLE|PKCS12_NO_PERSIST_KEY|PKCS12_ALWAYS_CNG_KSP);
  require(c.store!=nullptr,"Windows could not open the protected HTTPS identity");
  c.cert=CertEnumCertificatesInStore(c.store,nullptr);require(c.cert!=nullptr,"HTTPS identity has no certificate");
  // NO_PERSIST attaches the ephemeral key to the certificate context. Borrow
  // that handle directly; acquiring by provider name would reopen a keyset
  // which deliberately does not exist. The context owns and frees this key.
  NCRYPT_KEY_HANDLE signingKey{};DWORD keySize=sizeof(signingKey);
  require(CertGetCertificateContextProperty(c.cert,CERT_NCRYPT_KEY_HANDLE_PROP_ID,&signingKey,&keySize)&&signingKey,"Cannot access the in-memory HTTPS signing key");
  // Permit the transient DER conversion of our own ephemeral imported key.
  // No NCRYPT_PERSIST_FLAG: this policy is confined to this in-memory handle.
  DWORD exportPolicy=NCRYPT_ALLOW_EXPORT_FLAG|NCRYPT_ALLOW_PLAINTEXT_EXPORT_FLAG;
  require_crypto(NCryptSetProperty(signingKey,NCRYPT_EXPORT_POLICY_PROPERTY,reinterpret_cast<BYTE*>(&exportPolicy),sizeof(exportPolicy),0),"Cannot prepare the HTTPS key encoding");
  DWORD size{};require_crypto(NCryptExportKey(signingKey,0,NCRYPT_PKCS8_PRIVATE_KEY_BLOB,nullptr,nullptr,0,&size,0),"Cannot size the HTTPS key");
  QByteArray der(int(size),0);WipeBytes wipeDer{der};
  require_crypto(NCryptExportKey(signingKey,0,NCRYPT_PKCS8_PRIVATE_KEY_BLOB,nullptr,reinterpret_cast<BYTE*>(der.data()),DWORD(der.size()),&size,0),"Cannot decode the HTTPS key");
  QSslKey key(der,QSsl::Rsa,QSsl::Der,QSsl::PrivateKey);
  QSslCertificate certificate(QByteArray(reinterpret_cast<const char*>(c.cert->pbCertEncoded),int(c.cert->cbCertEncoded)),QSsl::Der);
  require(!key.isNull()&&!certificate.isNull(),"Schannel could not read the HTTPS identity");
  return {key,certificate};
}
}
QSslConfiguration local_tls(const QString &directory,const QString &address,QString &fingerprint){
  require(QDir().mkpath(directory),"Cannot create companion data directory");
  // v2 adds root-import constraints and Apple's required serverAuth EKU.
  auto path=directory+"/https-v2-"+address+".dpapi";QByteArray pfx;WipeBytes wipePfx{pfx};
  QFile saved(path);
  if(saved.open(QIODevice::ReadOnly))pfx=protect(saved.readAll(),false);
  else {pfx=create(address);QSaveFile out(path);require(out.open(QIODevice::WriteOnly),"Cannot save HTTPS identity");
    auto encrypted=protect(pfx,true);require(out.write(encrypted)==encrypted.size() && out.commit(),"Cannot save protected HTTPS identity");}
  auto [key,cert]=unpack(pfx);
  require(cert.expiryDate()>QDateTime::currentDateTimeUtc(),"Companion HTTPS certificate expired; create and trust a new identity before using it");
  QSaveFile publicCert(directory+"/https-"+address+".cer");auto der=cert.toDer();
  require(publicCert.open(QIODevice::WriteOnly) && publicCert.write(der)==der.size() && publicCert.commit(),"Cannot export the public pairing certificate");
  fingerprint=QString::fromLatin1(cert.digest(QCryptographicHash::Sha256).toHex(':'));
  auto ssl=QSslConfiguration::defaultConfiguration();ssl.setLocalCertificate(cert);ssl.setPrivateKey(key);
  ssl.setProtocol(QSsl::TlsV1_2OrLater);ssl.setPeerVerifyMode(QSslSocket::VerifyNone);
  ssl.setAllowedNextProtocols({QByteArray("http/1.1")});return ssl;
}
}
