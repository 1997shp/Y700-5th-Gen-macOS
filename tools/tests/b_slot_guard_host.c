/* Model only the Android block devices. Exercise the actual --check-b-slot CLI
 * without root, loop devices or a runtime override of /dev/block/by-name. */
#undef NDEBUG
#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static const char *fixture, *part;
static const char *const names[] = {
    "xbl_b", "xbl_config_b", "uefi_b", "abl_b", "tz_b", "init_boot_b"
};

static char *resolve(const char *path, char *out) {
    if (!strcmp(path, "/dev/block/by-name/boot_a")) return strcpy(out, "/dev/block/sdf7");
    assert(!strcmp(path, "/dev/block/by-name/boot_b"));
    if (!strcmp(fixture, "split")) return strcpy(out, "/dev/block/sdg8");
    if (!strcmp(fixture, "alias")) return strcpy(out, "/dev/block/sdf7");
    return strcpy(out, "/dev/block/sdf8");
}

static int device(const char *path, struct stat *st) {
    st->st_mode = S_IFBLK;
    st->st_rdev = path[strlen(path) - 1];
    return 0;
}

static int open_part(const char *path, int flags) {
    const char *prefix = "/dev/block/by-name/";
    assert(flags == O_RDONLY && !strncmp(path, prefix, strlen(prefix)));
    part = path + strlen(prefix);
    size_t i = 0;
    while (i < sizeof(names) / sizeof(names[0]) && strcmp(names[i], part)) i++;
    assert(i < sizeof(names) / sizeof(names[0]));
    if (!strcmp(fixture, "missing")) { errno = ENOENT; return -1; }
    return 42;
}

static off_t part_size(void) {
    if (!strcmp(fixture, "tiny")) return 4095;
    return !strcmp(part, "tz_b") ? 4096 : 2 * 1024 * 1024;
}

static ssize_t sample(int fd, void *buf, size_t n, off_t off) {
    assert(fd == 42 && n <= 1024 * 1024 && off + (off_t)n <= part_size());
    if (!strcmp(fixture, "read-error")) { errno = EIO; return -1; }
    if (!strcmp(fixture, "short")) {
        if (off) return 0;
        memset(buf, 1, 64);
        return 64;
    }
    memset(buf, !strcmp(fixture, "erased") ? 0xff : 0, n);
    if (strcmp(fixture, "erased") && strcmp(fixture, part)) ((char *)buf)[n - 1] = 1;
    return (ssize_t)n;
}

static ssize_t reject_write(int fd, const void *buf, size_t n, off_t off) {
    (void)fd; (void)buf; (void)n; (void)off;
    abort();
}

#define realpath resolve
#define stat(path, st) device(path, st)
#define fstat(fd, st) device(part, st)
#define open open_part
#define lseek(fd, off, whence) part_size()
#define pread sample
#define pwrite reject_write
#define fsync(fd) abort()
#define close(fd) ((void)(fd))
#define main tries_main
#include "../baldur-set-tries1.c"
#undef main

int main(int argc, char **argv) {
    fixture = getenv("FIXTURE");
    assert(fixture && argc == 2);
    return tries_main(argc, argv);
}
