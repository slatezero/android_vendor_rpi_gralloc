#define LOG_TAG "gralloc.rpi"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <linux/fb.h>

#include <cutils/ashmem.h>
#include <cutils/log.h>
#include <cutils/properties.h>
#include <hardware/hardware.h>
#include <hardware/gralloc.h>

#include <drm/drm.h>
#include <drm/drm_mode.h>
#include <drm/drm_fourcc.h>

#ifndef ALOGE
#define ALOGE LOGE
#define ALOGW LOGW
#define ALOGI LOGI
#endif

#define ZW_CONNECTED 1
#define NUM_FB 2
#define PAGE_ALIGN(x) (((x) + 4095) & ~4095)
#define ZW_MAGIC 0x5a455230
#define ZW_FLAG_FB 1
#define PANEL_FB_ID "fb_ili9341"

enum { ZW_NONE, ZW_HDMI, ZW_PANEL };

typedef struct zw_handle {
    native_handle_t nh;
    int fd;
    int magic;
    int flags;
    int size;
    int offset;
    int base;
    int pid;
} zw_handle_t;

#define ZW_NUM_FDS 1
#define ZW_NUM_INTS ((int)((sizeof(zw_handle_t) - sizeof(native_handle_t)) / sizeof(int)) - ZW_NUM_FDS)

typedef struct {
    int ready;
    int kind;
    int width, height, bpp, hal_format;
    float xdpi, ydpi, fps;
    int shown;

    int drm_fd;
    uint32_t connector_id, crtc_id;
    struct drm_mode_modeinfo mode;
    uint32_t fourcc;

    int fb_fd;
    void* fb_map;
    size_t fb_len;
    uint32_t fb_line;

    struct {
        uint32_t gem, fb_id, pitch;
        size_t size;
        void* map;
        int taken;
    } buf[NUM_FB];
} zw_display_t;

typedef struct {
    gralloc_module_t base;
    pthread_mutex_t mtx;
    zw_display_t disp;
} zw_module_t;

extern zw_module_t HAL_MODULE_INFO_SYM;
#define MOD (&HAL_MODULE_INFO_SYM)

static zw_handle_t* handle_create(int fd, int flags, int size, int offset)
{
    zw_handle_t* h = (zw_handle_t*) calloc(1, sizeof(*h));
    if (!h) return NULL;
    h->nh.version = sizeof(native_handle_t);
    h->nh.numFds = ZW_NUM_FDS;
    h->nh.numInts = ZW_NUM_INTS;
    h->fd = fd;
    h->magic = ZW_MAGIC;
    h->flags = flags;
    h->size = size;
    h->offset = offset;
    h->pid = getpid();
    return h;
}

static int handle_validate(buffer_handle_t handle)
{
    const zw_handle_t* h = (const zw_handle_t*) handle;
    if (!h || h->nh.version != sizeof(native_handle_t) ||
        h->nh.numFds != ZW_NUM_FDS || h->nh.numInts != ZW_NUM_INTS ||
        h->magic != ZW_MAGIC)
        return -EINVAL;
    return 0;
}

static int drm_ioctl(int fd, unsigned long req, void* arg)
{
    int r;
    do { r = ioctl(fd, req, arg); } while (r < 0 && (errno == EINTR || errno == EAGAIN));
    return r;
}

/* HDMI */

static int pick_mode(const struct drm_mode_modeinfo* m, uint32_t n)
{
    char prop[PROPERTY_VALUE_MAX];
    int w = 0, h = 0;
    uint32_t i;
    if (property_get("ro.zerow.mode", prop, "") > 0 && sscanf(prop, "%dx%d", &w, &h) == 2) {
        for (i = 0; i < n; i++)
            if (m[i].hdisplay == w && m[i].vdisplay == h) return i;
    }
    for (i = 0; i < n; i++)
        if (m[i].type & DRM_MODE_TYPE_PREFERRED) return i;
    return 0;
}

static int drm_probe(zw_display_t* d)
{
    struct drm_mode_card_res res;
    uint32_t i, j, ncrtc, nconn;
    uint32_t *crtcs, *conns;
    int found = -ENODEV;

    memset(&res, 0, sizeof(res));
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0) return -errno;
    ncrtc = res.count_crtcs;
    nconn = res.count_connectors;
    ALOGI("hdmi: drm has %u crtcs, %u connectors", ncrtc, nconn);
    crtcs = (uint32_t*) calloc(ncrtc ? ncrtc : 1, sizeof(uint32_t));
    conns = (uint32_t*) calloc(nconn ? nconn : 1, sizeof(uint32_t));
    memset(&res, 0, sizeof(res));
    res.crtc_id_ptr = (uintptr_t) crtcs;
    res.count_crtcs = ncrtc;
    res.connector_id_ptr = (uintptr_t) conns;
    res.count_connectors = nconn;
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_GETRESOURCES, &res) < 0) {
        found = -errno;
        goto out;
    }

    for (i = 0; i < nconn && found != 0; i++) {
        struct drm_mode_get_connector c;
        struct drm_mode_modeinfo* modes;
        uint32_t *encs, nm, ne, enc_id, crtc = 0;
        int mi;

        memset(&c, 0, sizeof(c));
        c.connector_id = conns[i];
        if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_GETCONNECTOR, &c) < 0) continue;
        ALOGI("hdmi: connector %u type %u connection %u modes %u", conns[i], c.connector_type,
              c.connection, c.count_modes);
        if (c.connection != ZW_CONNECTED || c.count_modes == 0) continue;

        nm = c.count_modes;
        ne = c.count_encoders;
        modes = (struct drm_mode_modeinfo*) calloc(nm, sizeof(*modes));
        encs = (uint32_t*) calloc(ne ? ne : 1, sizeof(uint32_t));
        memset(&c, 0, sizeof(c));
        c.connector_id = conns[i];
        c.modes_ptr = (uintptr_t) modes;
        c.count_modes = nm;
        c.encoders_ptr = (uintptr_t) encs;
        c.count_encoders = ne;
        if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_GETCONNECTOR, &c) < 0) {
            free(modes); free(encs);
            continue;
        }

        enc_id = c.encoder_id ? c.encoder_id : (ne ? encs[0] : 0);
        if (enc_id) {
            struct drm_mode_get_encoder e;
            memset(&e, 0, sizeof(e));
            e.encoder_id = enc_id;
            if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_GETENCODER, &e) == 0) {
                crtc = e.crtc_id;
                for (j = 0; !crtc && j < ncrtc; j++)
                    if (e.possible_crtcs & (1u << j)) crtc = crtcs[j];
            }
        }
        if (crtc) {
            mi = pick_mode(modes, c.count_modes < nm ? c.count_modes : nm);
            d->connector_id = conns[i];
            d->crtc_id = crtc;
            d->mode = modes[mi];
            d->xdpi = d->ydpi = c.mm_width ? (d->mode.hdisplay * 25.4f / c.mm_width) : 160.0f;
            d->fps = d->mode.vrefresh ? (float) d->mode.vrefresh : 60.0f;
            found = 0;
        }
        free(modes);
        free(encs);
    }
out:
    free(crtcs);
    free(conns);
    return found;
}

static int drm_set_crtc(zw_display_t* d, int idx)
{
    struct drm_mode_crtc crtc;
    uint32_t conn = d->connector_id;
    memset(&crtc, 0, sizeof(crtc));
    crtc.crtc_id = d->crtc_id;
    crtc.fb_id = d->buf[idx].fb_id;
    crtc.set_connectors_ptr = (uintptr_t) &conn;
    crtc.count_connectors = 1;
    crtc.mode_valid = 1;
    crtc.mode = d->mode;
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_SETCRTC, &crtc) < 0) return -errno;
    d->shown = idx;
    return 0;
}

static int drm_create_buffer(zw_display_t* d, int i)
{
    struct drm_mode_create_dumb cd;
    struct drm_mode_map_dumb md;
    struct drm_mode_fb_cmd2 f2;

    memset(&cd, 0, sizeof(cd));
    cd.width = d->width;
    cd.height = d->height;
    cd.bpp = d->bpp;
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_CREATE_DUMB, &cd) < 0) return -errno;
    d->buf[i].gem = cd.handle;
    d->buf[i].pitch = cd.pitch;
    d->buf[i].size = cd.size;

    memset(&md, 0, sizeof(md));
    md.handle = cd.handle;
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_MAP_DUMB, &md) < 0) return -errno;
    d->buf[i].map = mmap(0, cd.size, PROT_READ | PROT_WRITE, MAP_SHARED, d->drm_fd, md.offset);
    if (d->buf[i].map == MAP_FAILED) { d->buf[i].map = NULL; return -errno; }
    memset(d->buf[i].map, 0, cd.size);

    memset(&f2, 0, sizeof(f2));
    f2.width = d->width;
    f2.height = d->height;
    f2.pixel_format = d->fourcc;
    f2.handles[0] = cd.handle;
    f2.pitches[0] = cd.pitch;
    if (drm_ioctl(d->drm_fd, DRM_IOCTL_MODE_ADDFB2, &f2) < 0) return -errno;
    d->buf[i].fb_id = f2.fb_id;
    return 0;
}

static int hdmi_setup(zw_display_t* d)
{
    char v[PROPERTY_VALUE_MAX];
    int i, r;

    /* ICS ueventd has no "drm" subsystem case, so it creates /dev/card0
     * instead of /dev/dri/card0. Try both. */
    static const char* const card_paths[] = {
        "/dev/dri/card0", "/dev/card0", "/dev/graphics/card0", NULL
    };
    int pi;
    d->drm_fd = -1;
    for (pi = 0; card_paths[pi]; pi++) {
        d->drm_fd = open(card_paths[pi], O_RDWR);
        if (d->drm_fd >= 0) {
            ALOGI("hdmi: opened %s", card_paths[pi]);
            break;
        }
        ALOGW("hdmi: open %s failed: %s", card_paths[pi], strerror(errno));
    }
    if (d->drm_fd < 0) return -ENOENT;
    fcntl(d->drm_fd, F_SETFD, FD_CLOEXEC);
    if (ioctl(d->drm_fd, DRM_IOCTL_SET_MASTER, 0) < 0)
        ALOGW("hdmi: SET_MASTER failed: %s (SETCRTC may be refused)", strerror(errno));

    r = drm_probe(d);
    if (r < 0) {
        ALOGE("hdmi: drm_probe failed: %s (no connected connector with modes, or no crtc)", strerror(-r));
        goto fail;
    }
    ALOGI("hdmi: connector %u crtc %u mode %ux%u@%u", d->connector_id, d->crtc_id,
          d->mode.hdisplay, d->mode.vdisplay, d->mode.vrefresh);

    d->width = d->mode.hdisplay;
    d->height = d->mode.vdisplay;
    property_get("persist.zerow.fb32", v, "0");
    if (v[0] == '1') {
        d->fourcc = DRM_FORMAT_XBGR8888; d->bpp = 32; d->hal_format = HAL_PIXEL_FORMAT_RGBX_8888;
    } else {
        d->fourcc = DRM_FORMAT_RGB565;   d->bpp = 16; d->hal_format = HAL_PIXEL_FORMAT_RGB_565;
    }

    for (i = 0; i < NUM_FB; i++) {
        r = drm_create_buffer(d, i);
        if (r < 0) {
            ALOGE("hdmi: create buffer %d failed: %s (dumb buffer / mmap / ADDFB2)", i, strerror(-r));
            goto fail;
        }
    }
    r = drm_set_crtc(d, 0);
    if (r < 0) {
        ALOGE("hdmi: SETCRTC failed: %s", strerror(-r));
        goto fail;
    }
    d->kind = ZW_HDMI;
    return 0;
fail:
    close(d->drm_fd);
    d->drm_fd = -1;
    return r < 0 ? r : -EIO;
}

static int drm_wait_flip(int fd)
{
    for (;;) {
        struct pollfd p;
        uint32_t buf[64];
        ssize_t n, off = 0;
        int r;

        p.fd = fd; p.events = POLLIN; p.revents = 0;
        r = poll(&p, 1, 1000);
        if (r < 0) { if (errno == EINTR) continue; return -errno; }
        if (r == 0) return -ETIMEDOUT;
        n = read(fd, buf, sizeof(buf));
        if (n < 0) { if (errno == EINTR || errno == EAGAIN) continue; return -errno; }
        while (off + (ssize_t) sizeof(struct drm_event) <= n) {
            struct drm_event* e = (struct drm_event*) ((char*) buf + off);
            if (e->length < sizeof(*e)) break;
            if (e->type == DRM_EVENT_FLIP_COMPLETE) return 0;
            off += e->length;
        }
    }
}

static int hdmi_flip(zw_display_t* d, int idx)
{
    int tries = 0, r;
    for (;;) {
        struct drm_mode_crtc_page_flip pf;
        memset(&pf, 0, sizeof(pf));
        pf.crtc_id = d->crtc_id;
        pf.fb_id = d->buf[idx].fb_id;
        pf.flags = DRM_MODE_PAGE_FLIP_EVENT;
        if (ioctl(d->drm_fd, DRM_IOCTL_MODE_PAGE_FLIP, &pf) == 0) break;
        if (errno == EINTR) continue;
        if (errno == EBUSY && tries++ < 50) { usleep(2000); continue; }
        ALOGW("page flip failed (%s), using SETCRTC", strerror(errno));
        return drm_set_crtc(d, idx);
    }
    r = drm_wait_flip(d->drm_fd);
    d->shown = idx;
    return r;
}

/* panel */

static int panel_setup(zw_display_t* d)
{
    char path[32];
    int n, i;

    for (n = 0; n < 4; n++) {
        struct fb_fix_screeninfo fix;
        struct fb_var_screeninfo var;
        int fd;

        snprintf(path, sizeof(path), "/dev/graphics/fb%d", n);
        fd = open(path, O_RDWR);
        if (fd < 0) {
            snprintf(path, sizeof(path), "/dev/fb%d", n);
            fd = open(path, O_RDWR);
        }
        if (fd < 0) continue;
        if (ioctl(fd, FBIOGET_FSCREENINFO, &fix) < 0 ||
            strncmp(fix.id, PANEL_FB_ID, strlen(PANEL_FB_ID)) ||
            ioctl(fd, FBIOGET_VSCREENINFO, &var) < 0 ||
            var.bits_per_pixel != 16) {
            close(fd);
            continue;
        }
        d->fb_map = mmap(0, fix.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (d->fb_map == MAP_FAILED) {
            d->fb_map = NULL;
            close(fd);
            continue;
        }
        d->fb_fd = fd;
        d->fb_len = fix.smem_len;
        d->fb_line = fix.line_length;
        d->width = var.xres;
        d->height = var.yres;
        d->bpp = 16;
        d->hal_format = HAL_PIXEL_FORMAT_RGB_565;
        d->xdpi = d->ydpi = (var.width > 0 && var.width < 1000) ? (var.xres * 25.4f / var.width) : 160.0f;
        d->fps = 30.0f;
        for (i = 0; i < NUM_FB; i++) {
            d->buf[i].pitch = d->width * 2;
            d->buf[i].size = PAGE_ALIGN(d->buf[i].pitch * d->height);
            d->buf[i].map = mmap(0, d->buf[i].size, PROT_READ | PROT_WRITE,
                                 MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
            if (d->buf[i].map == MAP_FAILED) {
                d->buf[i].map = NULL;
                return -ENOMEM;
            }
        }
        d->kind = ZW_PANEL;
        return 0;
    }
    return -ENODEV;
}

static int panel_post(zw_display_t* d, int idx)
{
    const uint8_t* src = (const uint8_t*) d->buf[idx].map;
    uint8_t* dst = (uint8_t*) d->fb_map;
    int y;

    if (d->fb_line == d->buf[idx].pitch) {
        memcpy(dst, src, d->buf[idx].pitch * d->height);
    } else {
        for (y = 0; y < d->height; y++)
            memcpy(dst + y * d->fb_line, src + y * d->buf[idx].pitch, d->buf[idx].pitch);
    }
    d->shown = idx;
    return 0;
}

/* no disp attached */

static int none_setup(zw_display_t* d)
{
    int i;
    d->width = 800;
    d->height = 480;
    d->bpp = 16;
    d->hal_format = HAL_PIXEL_FORMAT_RGB_565;
    d->xdpi = d->ydpi = 160.0f;
    d->fps = 30.0f;
    for (i = 0; i < NUM_FB; i++) {
        d->buf[i].pitch = d->width * 2;
        d->buf[i].size = PAGE_ALIGN(d->buf[i].pitch * d->height);
        d->buf[i].map = mmap(0, d->buf[i].size, PROT_READ | PROT_WRITE,
                             MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
        if (d->buf[i].map == MAP_FAILED) {
            d->buf[i].map = NULL;
            return -ENOMEM;
        }
    }
    d->kind = ZW_NONE;
    return 0;
}

/* call with MOD->mtx held */
static int display_ensure(zw_display_t* d)
{
    char v[PROPERTY_VALUE_MAX];
    int want_hdmi, want_panel;

    if (d->ready) return 0;
    d->drm_fd = -1;
    d->fb_fd = -1;

    property_get("ro.zerow.display", v, "auto");
    want_hdmi = strcmp(v, "panel") != 0;
    want_panel = strcmp(v, "hdmi") != 0;

    if (want_hdmi && hdmi_setup(d) == 0) {
        ALOGI("HDMI %dx%d@%.0f", d->width, d->height, d->fps);
    } else if (want_panel && panel_setup(d) == 0) {
        ALOGI("SPI panel %dx%d", d->width, d->height);
    } else {
        int r = none_setup(d);
        if (r < 0) return r;
        ALOGW("no display found, running headless");
    }
    d->ready = 1;
    return 0;
}

/* buffer alloc */

static int bpp_of(int format)
{
    switch (format) {
    case HAL_PIXEL_FORMAT_RGBA_8888:
    case HAL_PIXEL_FORMAT_RGBX_8888:
    case HAL_PIXEL_FORMAT_BGRA_8888: return 4;
    case HAL_PIXEL_FORMAT_RGB_888:   return 3;
    case HAL_PIXEL_FORMAT_RGB_565:
    case HAL_PIXEL_FORMAT_RGBA_5551:
    case HAL_PIXEL_FORMAT_RGBA_4444: return 2;
    default: return 0;
    }
}

static int alloc_sw(int w, int h, int format, buffer_handle_t* out, int* stride)
{
    int size, st, fd;
    void* base;
    zw_handle_t* hnd;

    if (format == HAL_PIXEL_FORMAT_YV12) {
        int cst;
        st = (w + 15) & ~15;
        cst = ((st / 2) + 15) & ~15;
        size = st * h + 2 * cst * ((h + 1) / 2);
    } else {
        int bpp = bpp_of(format);
        if (!bpp) return -EINVAL;
        st = (w + 31) & ~31;
        size = st * h * bpp;
    }
    size = PAGE_ALIGN(size);

    fd = ashmem_create_region("gralloc-buffer", size);
    if (fd < 0) return -errno;
    if (ashmem_set_prot_region(fd, PROT_READ | PROT_WRITE) < 0) { close(fd); return -errno; }
    base = mmap(0, size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    if (base == MAP_FAILED) { int e = errno; close(fd); return -e; }
    hnd = handle_create(fd, 0, size, 0);
    if (!hnd) { munmap(base, size); close(fd); return -ENOMEM; }
    hnd->base = (int)(intptr_t) base;
    *out = &hnd->nh;
    *stride = st;
    return 0;
}

static int alloc_fb(int w, int h, int format, buffer_handle_t* out, int* stride)
{
    zw_display_t* d = &MOD->disp;
    zw_handle_t* hnd;
    int i, r;

    pthread_mutex_lock(&MOD->mtx);
    r = display_ensure(d);
    if (r == 0 && (w != d->width || h != d->height || format != d->hal_format))
        r = -EINVAL;
    if (r == 0) {
        int fd = d->kind == ZW_HDMI ? d->drm_fd : -1;
        r = -ENOMEM;
        for (i = 0; i < NUM_FB; i++) {
            if (d->buf[i].taken) continue;
            hnd = handle_create(fd, ZW_FLAG_FB, (int) d->buf[i].size, i);
            if (!hnd) break;
            hnd->base = (int)(intptr_t) d->buf[i].map;
            d->buf[i].taken = 1;
            *out = &hnd->nh;
            *stride = d->buf[i].pitch / (d->bpp / 8);
            r = 0;
            break;
        }
    }
    pthread_mutex_unlock(&MOD->mtx);
    return r;
}

static int gralloc_alloc(alloc_device_t* dev, int w, int h, int format, int usage,
        buffer_handle_t* handle, int* stride)
{
    if (!handle || !stride || w <= 0 || h <= 0) return -EINVAL;
    if (usage & GRALLOC_USAGE_HW_FB) return alloc_fb(w, h, format, handle, stride);
    return alloc_sw(w, h, format, handle, stride);
}

static int gralloc_free(alloc_device_t* dev, buffer_handle_t handle)
{
    zw_handle_t* h = (zw_handle_t*) handle;
    if (handle_validate(handle)) return -EINVAL;
    if (h->flags & ZW_FLAG_FB) {
        pthread_mutex_lock(&MOD->mtx);
        if (h->offset >= 0 && h->offset < NUM_FB) MOD->disp.buf[h->offset].taken = 0;
        pthread_mutex_unlock(&MOD->mtx);
    } else {
        if (h->base) munmap((void*)(intptr_t) h->base, h->size);
        close(h->fd);
    }
    h->magic = 0;
    free(h);
    return 0;
}

static int rpi_gralloc_close(struct hw_device_t* dev)
{
    free(dev);
    return 0;
}

static int gralloc_register_buffer(const gralloc_module_t* m, buffer_handle_t handle)
{
    zw_handle_t* h = (zw_handle_t*) handle;
    void* p;
    if (handle_validate(handle)) return -EINVAL;
    if (h->pid == getpid()) return 0;
    h->base = 0;
    if (h->flags & ZW_FLAG_FB) return 0;
    p = mmap(0, h->size, PROT_READ | PROT_WRITE, MAP_SHARED, h->fd, 0);
    if (p == MAP_FAILED) return -errno;
    h->base = (int)(intptr_t) p;
    return 0;
}

static int gralloc_unregister_buffer(const gralloc_module_t* m, buffer_handle_t handle)
{
    zw_handle_t* h = (zw_handle_t*) handle;
    if (handle_validate(handle)) return -EINVAL;
    if (h->pid != getpid() && !(h->flags & ZW_FLAG_FB) && h->base) {
        munmap((void*)(intptr_t) h->base, h->size);
        h->base = 0;
    }
    return 0;
}

static int gralloc_lock(const gralloc_module_t* m, buffer_handle_t handle, int usage,
        int l, int t, int w, int h, void** vaddr)
{
    zw_handle_t* z = (zw_handle_t*) handle;
    if (handle_validate(handle)) return -EINVAL;
    if (usage & (GRALLOC_USAGE_SW_READ_MASK | GRALLOC_USAGE_SW_WRITE_MASK)) {
        if (!z->base) return -EINVAL;
        *vaddr = (void*)(intptr_t) z->base;
    }
    return 0;
}

static int gralloc_unlock(const gralloc_module_t* m, buffer_handle_t handle)
{
    return handle_validate(handle);
}

static int gralloc_perform(const gralloc_module_t* m, int op, ...)
{
    return -EINVAL;
}

/* framebuffer dev */

static int fb_set_swap_interval(struct framebuffer_device_t* dev, int interval)
{
    return (interval == 1) ? 0 : -EINVAL;
}

static int fb_post(struct framebuffer_device_t* dev, buffer_handle_t buffer)
{
    const zw_handle_t* h = (const zw_handle_t*) buffer;
    zw_display_t* d = &MOD->disp;
    int r = 0;
    if (handle_validate(buffer)) return -EINVAL;
    if (!(h->flags & ZW_FLAG_FB)) return -EINVAL;
    pthread_mutex_lock(&MOD->mtx);
    switch (d->kind) {
    case ZW_HDMI:  r = hdmi_flip(d, h->offset); break;
    case ZW_PANEL: r = panel_post(d, h->offset); break;
    default:       d->shown = h->offset; break;
    }
    pthread_mutex_unlock(&MOD->mtx);
    return r;
}

static int fb_composition_complete(struct framebuffer_device_t* dev)
{
    return 0;
}

static int fb_open(const struct hw_module_t* module, struct hw_device_t** device)
{
    zw_display_t* d = &MOD->disp;
    framebuffer_device_t* fb;
    int r;

    pthread_mutex_lock(&MOD->mtx);
    r = display_ensure(d);
    pthread_mutex_unlock(&MOD->mtx);
    if (r < 0) return r;

    fb = (framebuffer_device_t*) calloc(1, sizeof(*fb));
    if (!fb) return -ENOMEM;

    {
    const framebuffer_device_t tmp = {
        .common = {
            .tag = HARDWARE_DEVICE_TAG,
            .version = 0,
            .module = (struct hw_module_t*) module,
            .close = rpi_gralloc_close,
        },
        .flags = 0,
        .width = d->width,
        .height = d->height,
        .stride = d->buf[0].pitch / (d->bpp / 8),
        .format = d->hal_format,
        .xdpi = d->xdpi,
        .ydpi = d->ydpi,
        .fps = d->fps,
        .minSwapInterval = 1,
        .maxSwapInterval = 1,
        .setSwapInterval = fb_set_swap_interval,
        .post = fb_post,
        .compositionComplete = fb_composition_complete,
    };
    memcpy(fb, &tmp, sizeof(tmp));
    }
    *device = &fb->common;
    return 0;
}

static int gralloc_device_open(const struct hw_module_t* module, const char* name,
        struct hw_device_t** device)
{
    if (!strcmp(name, GRALLOC_HARDWARE_GPU0)) {
        alloc_device_t* dev = (alloc_device_t*) calloc(1, sizeof(*dev));
        if (!dev) return -ENOMEM;
        dev->common.tag = HARDWARE_DEVICE_TAG;
        dev->common.version = 0;
        dev->common.module = (struct hw_module_t*) module;
        dev->common.close = rpi_gralloc_close;
        dev->alloc = gralloc_alloc;
        dev->free = gralloc_free;
        *device = &dev->common;
        return 0;
    }
    if (!strcmp(name, GRALLOC_HARDWARE_FB0)) return fb_open(module, device);
    return -EINVAL;
}

static struct hw_module_methods_t gralloc_module_methods = {
    .open = gralloc_device_open
};

zw_module_t HAL_MODULE_INFO_SYM = {
    .base = {
        .common = {
            .tag = HARDWARE_MODULE_TAG,
            .version_major = 1,
            .version_minor = 0,
            .id = GRALLOC_HARDWARE_MODULE_ID,
            .name = "Raspberry Pi gralloc",
            .author = "Razdroid",
            .methods = &gralloc_module_methods,
        },
        .registerBuffer = gralloc_register_buffer,
        .unregisterBuffer = gralloc_unregister_buffer,
        .lock = gralloc_lock,
        .unlock = gralloc_unlock,
        .perform = gralloc_perform,
    },
    .mtx = PTHREAD_MUTEX_INITIALIZER,
};
