/*
 * loader.c - Image loaders: UF2 (RP2040 family), ELF32 (ARM) and raw BIN.
 *
 * UF2: https://github.com/microsoft/uf2 - 512-byte blocks, family ID
 *      0xe48bff56 for RP2040.
 * ELF: PT_LOAD segments are written at their physical (load) address, so
 *      initialised data lands in flash exactly as on a real board.
 * BIN: written at XIP_BASE (0x10000000).
 */
#include "rp2040.h"
#include <stdlib.h>
#include <string.h>

#define UF2_MAGIC0 0x0a324655u
#define UF2_MAGIC1 0x9e5d5157u
#define UF2_MAGIC_END 0x0ab16f30u
#define UF2_FLAG_NOT_MAIN_FLASH 0x00000001u
#define UF2_FLAG_FAMILY_ID      0x00002000u
#define RP2040_FAMILY_ID        0xe48bff56u

static uint32_t rd32le(const uint8_t *p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
static uint16_t rd16le(const uint8_t *p) { return (uint16_t)(p[0] | p[1] << 8); }

static uint8_t *read_file(const char *path, size_t *len)
{
    FILE *f = fopen(path, "rb");
    if (!f) return NULL;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (n < 0) { fclose(f); return NULL; }
    uint8_t *buf = malloc((size_t)n + 1);
    if (buf && fread(buf, 1, (size_t)n, f) != (size_t)n) { free(buf); buf = NULL; }
    fclose(f);
    *len = (size_t)n;
    return buf;
}

static void note(load_info_t *info, uint32_t addr, uint32_t len)
{
    if (!len) return;
    if (addr < info->lowest) info->lowest = addr;
    if (addr + len > info->highest) info->highest = addr + len;
    if ((addr >> 24) >= 0x10 && (addr >> 24) <= 0x13) info->to_flash = true;
    if ((addr >> 24) == 0x20 || (addr >> 24) == 0x21) info->to_ram = true;
}

static bool load_uf2(rp2040_t *sys, const uint8_t *d, size_t n, load_info_t *info)
{
    size_t blocks = 0;
    for (size_t off = 0; off + 512 <= n; off += 512) {
        const uint8_t *b = d + off;
        if (rd32le(b) != UF2_MAGIC0 || rd32le(b + 4) != UF2_MAGIC1 || rd32le(b + 508) != UF2_MAGIC_END) {
            fprintf(stderr, "uf2: bad magic in block at offset %zu\n", off);
            return false;
        }
        uint32_t flags = rd32le(b + 8), addr = rd32le(b + 12), size = rd32le(b + 16);
        if (flags & UF2_FLAG_NOT_MAIN_FLASH) continue;
        if ((flags & UF2_FLAG_FAMILY_ID) && rd32le(b + 28) != RP2040_FAMILY_ID) continue;
        if (size > 476) return false;
        if (!bus_load(sys, addr, b + 32, size)) {
            fprintf(stderr, "uf2: block targets unmapped address %08x\n", addr);
            return false;
        }
        note(info, addr, size);
        blocks++;
    }
    return blocks > 0;
}

static bool load_elf(rp2040_t *sys, const uint8_t *d, size_t n, load_info_t *info)
{
    if (n < 52 || d[4] != 1 /* ELFCLASS32 */ || d[5] != 1 /* little endian */) {
        fprintf(stderr, "elf: not a 32-bit little-endian ELF\n");
        return false;
    }
    if (rd16le(d + 18) != 40) { fprintf(stderr, "elf: not an ARM ELF\n"); return false; }
    info->entry = rd32le(d + 24);
    uint32_t phoff = rd32le(d + 28);
    uint16_t phentsize = rd16le(d + 42), phnum = rd16le(d + 44);
    for (uint32_t i = 0; i < phnum; i++) {
        size_t ph = phoff + (size_t)i * phentsize;
        if (ph + 32 > n) return false;
        const uint8_t *p = d + ph;
        if (rd32le(p) != 1) continue;                    /* PT_LOAD */
        uint32_t off = rd32le(p + 4), paddr = rd32le(p + 12), filesz = rd32le(p + 16);
        if (!filesz) continue;
        if ((size_t)off + filesz > n) return false;
        if (!bus_load(sys, paddr, d + off, filesz)) {
            fprintf(stderr, "elf: segment at %08x (%u bytes) is outside memory\n", paddr, filesz);
            return false;
        }
        note(info, paddr, filesz);
    }
    return true;
}

bool load_file(rp2040_t *sys, const char *path, load_info_t *info)
{
    size_t n = 0;
    uint8_t *d = read_file(path, &n);
    if (!d) { fprintf(stderr, "cannot read %s\n", path); return false; }
    memset(info, 0, sizeof *info);
    info->lowest = 0xffffffffu;
    bool ok;
    if (n >= 512 && rd32le(d) == UF2_MAGIC0 && rd32le(d + 4) == UF2_MAGIC1) ok = load_uf2(sys, d, n, info);
    else if (n >= 4 && d[0] == 0x7f && d[1] == 'E' && d[2] == 'L' && d[3] == 'F') ok = load_elf(sys, d, n, info);
    else {
        ok = n <= sys->flash_size && bus_load(sys, XIP_BASE, d, (uint32_t)n);
        if (ok) note(info, XIP_BASE, (uint32_t)n);
    }
    free(d);
    if (!ok) return false;

    /* choose the boot vector table */
    sys->boot_vector_valid = false;
    if (info->to_flash) {
        uint32_t cand[2] = { XIP_BASE + 0x100, XIP_BASE };     /* boot2 + vectors, or bare vectors */
        for (int i = 0; i < 2; i++) {
            uint32_t sp = bus_peek32(sys, cand[i]), pc = bus_peek32(sys, cand[i] + 4);
            if ((sp >> 24) == 0x20 && (pc & 1) && (pc >> 24) >= 0x10 && (pc >> 24) <= 0x20) {
                sys->boot_vector = cand[i]; sys->boot_vector_valid = true; break;
            }
        }
    } else if (info->to_ram) {
        uint32_t base = info->lowest;
        uint32_t sp = bus_peek32(sys, base), pc = bus_peek32(sys, base + 4);
        if ((sp >> 24) == 0x20 && (pc & 1)) { sys->boot_vector = base; sys->boot_vector_valid = true; }
        else if (info->entry) {
            /* no vector table at the start: synthesise one in the last 8 bytes of ROM */
            sys->boot_vector = ROM_SIZE - 0x100;
            uint8_t v[8];
            uint32_t s = SRAM_BASE + SRAM_SIZE, e = info->entry | 1;
            for (int k = 0; k < 4; k++) { v[k] = (uint8_t)(s >> (8 * k)); v[4 + k] = (uint8_t)(e >> (8 * k)); }
            memcpy(&sys->rom[sys->boot_vector], v, 8);
            sys->boot_vector_valid = true;
        }
    }
    return true;
}
