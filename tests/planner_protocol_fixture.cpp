// Disposable fake worker for process-fragmentation and controlled-failure tests.
// Has no controller code or machine-data access.
#include <array>
#include <bit>
#include <chrono>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <string>
#include <thread>
#ifdef _WIN32
#include <fcntl.h>
#include <io.h>
#endif
static void put32(std::string &bytes, std::uint32_t value) {
  for (unsigned i = 0; i < 4; ++i)
    bytes += static_cast<char>((value >> (8 * i)) & 255);
}
int main() {
#ifdef _WIN32
  _setmode(_fileno(stdin), _O_BINARY);
  _setmode(_fileno(stdout), _O_BINARY);
#endif
  const char *env = std::getenv("CONTOUR_PLANNER_FIXTURE");
  const std::string mode = env ? env : "fragmented";
  if (mode == "exit")
    return 17;
  std::fwrite(mode == "magic" ? "BADMAGIC" : "CTSTRM02", 8, 1, stdout);
  std::fflush(stdout);
  std::array<char, 16> command{};
  if (std::fread(command.data(), command.size(), 1, stdin) != 1)
    return 1;
  if (mode == "jog-hold-never-finishes") {
    std::uint64_t frames=0;
    do {
      const unsigned count=static_cast<unsigned char>(command[4]);
      std::string bytes="RSP2";put32(bytes,1);put32(bytes,count);
      put32(bytes,frames ? 4 : 0); // Keeps saying Holding, never Held/Done.
      put32(bytes,1);put32(bytes,0);put32(bytes,0);
      put32(bytes,3);put32(bytes,100);put32(bytes,0);put32(bytes,0);
      put32(bytes,unsigned(frames+count));put32(bytes,unsigned((frames+count)>>32));
      for(unsigned i=0;i<count;++i){put32(bytes,frames==0&&i==0?1:0);
        put32(bytes,0);put32(bytes,0);put32(bytes,3);put32(bytes,0);put32(bytes,0);}
      frames+=count;std::fwrite(bytes.data(),bytes.size(),1,stdout);std::fflush(stdout);
    } while(std::fread(command.data(),command.size(),1,stdin)==1);
    return 0;
  }
  if (mode == "jog-late-first") {
    if (const char *ready = std::getenv("CONTOUR_PLANNER_READY_FILE")) {
      std::ofstream signal(ready);
      signal << "first pull received";
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  }
  if (mode == "stall") {
    std::this_thread::sleep_for(std::chrono::seconds(5));
    return 0;
  }
  std::string reply = "RSP2";
  put32(reply, 1);
  put32(reply, mode == "quota" ? 65 : 1);
  put32(reply, 2);
  put32(reply, mode == "counter" ? 2 : 1);
  put32(reply, 0);
  put32(reply, 0);
  put32(reply, 1);
  put32(reply, 100);
  put32(reply, 0);
  put32(reply, 0);
  put32(reply, 1);
  put32(reply, 0);
  put32(reply, 1);
  put32(reply, 0);
  put32(reply, 0);
  put32(reply, 1);
  put32(reply, 0);
  put32(reply, 0);
  if (mode == "truncated")
    reply.resize(57);
  for (char byte : reply) {
    std::fwrite(&byte, 1, 1, stdout);
    std::fflush(stdout);
    if (mode == "fragmented")
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return 0;
}
