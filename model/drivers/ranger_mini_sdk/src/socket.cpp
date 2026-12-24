#include "ranger_mini_sdk/socket.hpp"
#include <array>
#include <cerrno>
#include <cstring>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/can/error.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/file.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <system_error>
#include <ctime>

namespace rm3 {
namespace {
void check(int r) { if (r<0) throw std::system_error(errno,std::generic_category(),"SocketCAN"); }
}
Bus::~Bus(){ if (fd_>=0) ::close(fd_); if (lock_>=0) ::close(lock_); }
void Bus::open(const std::string &name,bool write) {
  if (name.empty() || name.size()>=IFNAMSIZ) throw std::invalid_argument("CAN interface required");
  sockaddr_can addr{};
  addr.can_family=AF_CAN;
  addr.can_ifindex=if_nametoindex(name.c_str());
  if (!addr.can_ifindex) throw std::runtime_error("missing CAN interface "+name);
  const auto file="/tmp/rm3-can-"+std::to_string(addr.can_ifindex)+".lock";
  lock_=::open(file.c_str(),O_RDWR|O_CREAT|O_CLOEXEC|O_NOFOLLOW,0600);
  check(lock_);
  check(flock(lock_,LOCK_EX|LOCK_NB));
  fd_=::socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW); check(fd_);
  can_filter filters[6]{};
  int j=0;
  for(unsigned id : {0x211,0x221,0x271,0x281,0x291,0x361})
    filters[j++]={id,CAN_EFF_FLAG|CAN_RTR_FLAG|CAN_SFF_MASK};
  check(setsockopt(fd_,SOL_CAN_RAW,CAN_RAW_FILTER,filters,sizeof(filters)));
  const can_err_mask_t mask=CAN_ERR_BUSOFF|CAN_ERR_RESTARTED|CAN_ERR_CRTL;
  check(setsockopt(fd_,SOL_CAN_RAW,CAN_RAW_ERR_FILTER,&mask,sizeof(mask)));
  const int on=1;
  check(setsockopt(fd_,SOL_SOCKET,SO_TIMESTAMPNS,&on,sizeof(on)));
  check(bind(fd_,reinterpret_cast<const sockaddr*>(&addr),sizeof(addr)));
  write_=write;
}
int Bus::read(Frame &out,Time &age) {
  can_frame f{};
  iovec io{&f,sizeof(f)};
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(timespec))]{};
  msghdr msg{};
  msg.msg_iov=&io;msg.msg_iovlen=1;msg.msg_control=control;msg.msg_controllen=sizeof(control);
  auto n=recvmsg(fd_,&msg,MSG_DONTWAIT);
  if (n<0 && (errno==EAGAIN || errno==EINTR)) return 0;
  check(n);
  if(n!=CAN_MTU || (f.can_id & (CAN_ERR_FLAG|CAN_RTR_FLAG|CAN_EFF_FLAG)) ||
     (msg.msg_flags & (MSG_TRUNC|MSG_CTRUNC))) return -1;
  for(auto c=CMSG_FIRSTHDR(&msg);c;c=CMSG_NXTHDR(&msg,c)) {
    if(c->cmsg_level!=SOL_SOCKET || c->cmsg_type!=SCM_TIMESTAMPNS) continue;
    timespec rx{},now{};
    std::memcpy(&rx,CMSG_DATA(c),sizeof(rx));
    clock_gettime(CLOCK_REALTIME,&now);
    age=(now.tv_sec-rx.tv_sec)*1000000000LL+now.tv_nsec-rx.tv_nsec;
    if(age<0 || age>=timeout) return -1;
    out.id=f.can_id;out.dlc=f.can_dlc;
    std::memcpy(out.data.data(),f.data,8);
    return 1;
  }
  return -1;
}
void Bus::send(Frame f) {
  if (!write_ || !(f.id==0x111 || f.id==0x141 || f.id==0x421))
    throw std::runtime_error("TX not permitted");
  can_frame msg{};msg.can_id=f.id;msg.can_dlc=f.dlc;
  std::memcpy(msg.data,f.data.data(),8);
  const int n=::write(fd_,&msg,sizeof(msg));check(n);
  if (n!=CAN_MTU) throw std::runtime_error("partial CAN write");
}
}  // namespace rm3
