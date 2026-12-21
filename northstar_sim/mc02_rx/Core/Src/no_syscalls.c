/* No filesystem or console. Never acknowledge a newlib I/O request as successful. */
#include <errno.h>
#include <sys/types.h>
static int unavailable(void){errno=ENOSYS;return -1;}
int _close(int fd){(void)fd;return unavailable();}
off_t _lseek(int fd,off_t offset,int whence){
    (void)fd;(void)offset;(void)whence;return unavailable();
}
ssize_t _read(int fd,void *buf,size_t len){
    (void)fd;(void)buf;(void)len;return unavailable();
}
ssize_t _write(int fd,const void *buf,size_t len){
    (void)fd;(void)buf;(void)len;return unavailable();
}
