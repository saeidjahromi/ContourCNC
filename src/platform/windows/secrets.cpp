// Windows implementation of contour/platform/secrets.hpp: DPAPI, bound to the current
// Windows user on this computer.
#include <contour/platform/secrets.hpp>
#include <windows.h>
#include <wincrypt.h>

namespace contour::platform {
bool protect_for_current_user(const QByteArray &bytes, bool encrypt, const wchar_t *description,
                              QByteArray &output) {
  output.clear();
  DATA_BLOB input{DWORD(bytes.size()),reinterpret_cast<BYTE*>(const_cast<char*>(bytes.data()))},out{};
  struct WipeBlob {
    DATA_BLOB &blob;
    ~WipeBlob(){if(blob.pbData){SecureZeroMemory(blob.pbData,blob.cbData);LocalFree(blob.pbData);}}
  } wipe{out};
  auto ok=encrypt?CryptProtectData(&input,description,nullptr,nullptr,nullptr,
                                  CRYPTPROTECT_UI_FORBIDDEN,&out):
                  CryptUnprotectData(&input,nullptr,nullptr,nullptr,nullptr,CRYPTPROTECT_UI_FORBIDDEN,&out);
  if(!ok)return false;
  output=QByteArray(reinterpret_cast<const char*>(out.pbData),out.cbData);
  return true;
}
} // namespace contour::platform
