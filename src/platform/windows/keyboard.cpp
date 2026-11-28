// Windows implementation of contour/platform/keyboard.hpp.
#include <contour/platform/keyboard.hpp>
#include <QtCore/qnamespace.h>
#include <windows.h>

namespace contour::platform {
bool physical_key_down(int key) {
  int vk=0;
  if(key>=Qt::Key_F1&&key<=Qt::Key_F24) vk=VK_F1+(key-Qt::Key_F1);
  else switch(key) {
    case Qt::Key_Left:vk=VK_LEFT;break; case Qt::Key_Right:vk=VK_RIGHT;break;
    case Qt::Key_Up:vk=VK_UP;break; case Qt::Key_Down:vk=VK_DOWN;break;
    case Qt::Key_PageUp:vk=VK_PRIOR;break; case Qt::Key_PageDown:vk=VK_NEXT;break;
    case Qt::Key_Escape:vk=VK_ESCAPE;break; case Qt::Key_Home:vk=VK_HOME;break;
    case Qt::Key_End:vk=VK_END;break; case Qt::Key_Insert:vk=VK_INSERT;break;
    case Qt::Key_Delete:vk=VK_DELETE;break; case Qt::Key_Space:vk=VK_SPACE;break;
    case Qt::Key_Tab:vk=VK_TAB;break; case Qt::Key_Return:case Qt::Key_Enter:vk=VK_RETURN;break;
    case Qt::Key_Backspace:vk=VK_BACK;break;
    default: if(key>=0x20&&key<=0xffff) { auto mapped=VkKeyScanW(static_cast<WCHAR>(key)); if(mapped!=-1)vk=mapped&0xff; }
  }
  // An unmappable key remains quarantined until its explicit key-up.
  return !vk || (GetAsyncKeyState(vk)&0x8000)!=0;
}
} // namespace contour::platform
