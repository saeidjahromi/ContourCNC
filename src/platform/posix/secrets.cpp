// POSIX/macOS implementation of contour/platform/secrets.hpp.
// NOT YET COMPILED OR TESTED ON A MAC. Written on Windows as the counterpart of
// src/platform/windows/secrets.cpp; see README.md in this folder.
//
// macOS: the secret itself is stored in the user's login Keychain as a generic-password
// item, and the "protected bytes" returned to the caller are only a reference to that item.
// The result is the same contract as DPAPI: the stored bytes are useless to another user or
// on another computer. Unlike DPAPI the secret is not wiped from memory by this code.
// Other POSIX systems: not available (returns false).
#include <contour/platform/secrets.hpp>
#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <QString>
#include <QUuid>
#include <Security/Security.h>
#endif

namespace contour::platform {
#ifdef __APPLE__
namespace {
const QByteArray reference_prefix = QByteArrayLiteral("contour-keychain-v1:");
struct Release {
  CFTypeRef value{};
  ~Release() {
    if (value)
      CFRelease(value);
  }
};
} // namespace
bool protect_for_current_user(const QByteArray &input, bool encrypt, const wchar_t *description,
                              QByteArray &output) {
  output.clear();
  Release service{QString::fromWCharArray(description ? description : L"ContourCNC").toCFString()};
  Release query{CFDictionaryCreateMutable(kCFAllocatorDefault, 0, &kCFTypeDictionaryKeyCallBacks,
                                          &kCFTypeDictionaryValueCallBacks)};
  auto dictionary = static_cast<CFMutableDictionaryRef>(const_cast<void *>(query.value));
  if (!service.value || !dictionary)
    return false;
  CFDictionarySetValue(dictionary, kSecClass, kSecClassGenericPassword);
  CFDictionarySetValue(dictionary, kSecAttrService, service.value);
  if (encrypt) {
    const auto account = QUuid::createUuid().toString(QUuid::WithoutBraces);
    Release account_string{account.toCFString()};
    Release data{CFDataCreate(kCFAllocatorDefault, reinterpret_cast<const UInt8 *>(input.constData()),
                              CFIndex(input.size()))};
    if (!account_string.value || !data.value)
      return false;
    CFDictionarySetValue(dictionary, kSecAttrAccount, account_string.value);
    CFDictionarySetValue(dictionary, kSecValueData, data.value);
    CFDictionarySetValue(dictionary, kSecAttrAccessible,
                         kSecAttrAccessibleAfterFirstUnlockThisDeviceOnly);
    if (SecItemAdd(dictionary, nullptr) != errSecSuccess)
      return false;
    output = reference_prefix + account.toUtf8();
    return true;
  }
  if (!input.startsWith(reference_prefix))
    return false;
  Release account_string{QString::fromUtf8(input.mid(reference_prefix.size())).toCFString()};
  if (!account_string.value)
    return false;
  CFDictionarySetValue(dictionary, kSecAttrAccount, account_string.value);
  CFDictionarySetValue(dictionary, kSecReturnData, kCFBooleanTrue);
  CFDictionarySetValue(dictionary, kSecMatchLimit, kSecMatchLimitOne);
  CFTypeRef found{};
  if (SecItemCopyMatching(dictionary, &found) != errSecSuccess || !found)
    return false;
  Release found_data{found};
  const auto data = static_cast<CFDataRef>(found);
  output = QByteArray(reinterpret_cast<const char *>(CFDataGetBytePtr(data)),
                      qsizetype(CFDataGetLength(data)));
  return true;
}
#else
bool protect_for_current_user(const QByteArray &, bool, const wchar_t *, QByteArray &output) {
  output.clear();
  return false;
}
#endif
} // namespace contour::platform
