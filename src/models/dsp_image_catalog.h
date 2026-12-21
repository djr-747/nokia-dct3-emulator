#ifndef DCT3_DSP_IMAGE_CATALOG_H
#define DCT3_DSP_IMAGE_CATALOG_H

#include <stddef.h>
#include <stdint.h>

#include "models/model.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum Dsp54ImageStatus {
    DSP54_IMAGE_STATUS_UNSUPPORTED = 0,
    DSP54_IMAGE_STATUS_SELECTABLE,
} Dsp54ImageStatus;

typedef enum Dsp54ImageWordOrder {
    DSP54_IMAGE_WORD_BE16 = 0,
} Dsp54ImageWordOrder;

/* Geometry describes bytes in a flat program image, not a RAM verdict or a
 * protocol decision. address_words includes any zero-filled tail expected by
 * the C54x loader; loaded_words is the number of words physically present. */
typedef struct Dsp54ImageGeometry {
    uint32_t file_bytes;
    uint32_t loaded_words;
    uint32_t address_base;
    uint32_t address_words;
    uint16_t word_bits;
    uint16_t ovly_end;
    uint8_t  c542;
    uint8_t  word_order;
} Dsp54ImageGeometry;

/* Complete text-DROM coverage required by the selected program image.  This
 * is image geometry, independent of handset topology or acquisition source. */
typedef struct Dsp54ImageDromGeometry {
    uint32_t address_base;
    uint32_t address_words;
} Dsp54ImageDromGeometry;

typedef struct Dsp54ImageSpec {
    Dsp54ImageId       id;
    Dsp54RfProtocol    protocol;
    Dsp54ImageStatus   status;
    const char        *name;
    const char        *program_path;
    const char        *sha1_hex;   /* pinned program bytes; NULL for custom */
    const char        *drom_path;
    const char        *drom_sha1_hex; /* pinned DROM bytes; NULL if unbound */
    Dsp54ImageDromGeometry drom_geometry;
    Dsp54ImageGeometry geometry;
} Dsp54ImageSpec;

/* Compatibility path labels are retained for diagnostics/migration only;
 * runtime image identity is the pinned content digest, never a path name. */
typedef struct Dsp54ImageAlias {
    Dsp54ImageId image;
    const char  *path;
} Dsp54ImageAlias;

/*
 * The caller supplies the handset profile's compatibility contract here.
 * The catalog deliberately does not know handset names or board topology:
 * one shared ROM image can therefore be selected by every compatible profile.
 */
typedef struct Dsp54ImageProfileBinding {
    Dsp54ImageId        default_image;
    Dsp54RfProtocolMask accepted_protocols;
} Dsp54ImageProfileBinding;

/* Filesystem identity and availability belong to the composition edge.  The
 * catalog receives only the resulting values; it never opens, canonicalizes,
 * or probes a file on behalf of the host. */
typedef struct Dsp54ImageHostEvidence {
    Dsp54ImageId override_image;
    int          override_exists;
    int          default_exists;
} Dsp54ImageHostEvidence;

#define DSP54_IMAGE_PROTOCOL_MASK(protocol) \
    DSP54_RF_PROTOCOL_MASK(protocol)

typedef enum Dsp54ImageResolveError {
    DSP54_IMAGE_RESOLVE_OK = 0,
    DSP54_IMAGE_RESOLVE_INVALID_BINDING,
    DSP54_IMAGE_RESOLVE_UNKNOWN_DEFAULT,
    DSP54_IMAGE_RESOLVE_MISSING_DEFAULT,
    DSP54_IMAGE_RESOLVE_UNKNOWN_OVERRIDE,
    DSP54_IMAGE_RESOLVE_MISSING_OVERRIDE,
    DSP54_IMAGE_RESOLVE_UNSUPPORTED,
    DSP54_IMAGE_RESOLVE_INCOMPATIBLE,
    DSP54_IMAGE_RESOLVE_DIGEST_MISMATCH,
    DSP54_IMAGE_RESOLVE_INVALID_PROTOCOL_OVERRIDE,
    DSP54_IMAGE_RESOLVE_PROTOCOL_WITHOUT_IMAGE,
    DSP54_IMAGE_RESOLVE_PROTOCOL_MISMATCH,
    DSP54_IMAGE_RESOLVE_PATH_TOO_LONG,
    DSP54_IMAGE_RESOLVE_DROM_UNAVAILABLE,
    DSP54_IMAGE_RESOLVE_INVALID_DROM_GEOMETRY,
    DSP54_IMAGE_RESOLVE_COSIM_REQUIRED,
} Dsp54ImageResolveError;

typedef struct Dsp54ImageResolution {
    const Dsp54ImageSpec      *spec;
    Dsp54ImageResolveError     error;
} Dsp54ImageResolution;

size_t dsp54_image_catalog_count(void);
const Dsp54ImageSpec *dsp54_image_catalog_at(size_t index);
const Dsp54ImageSpec *dsp54_image_spec(Dsp54ImageId id);
/* Path lookup remains a documentation/migration aid; runtime selection uses
 * dsp54_image_spec_for_sha1() after host-owned file hashing. */
const Dsp54ImageSpec *dsp54_image_spec_for_path(const char *path);
const Dsp54ImageSpec *dsp54_image_spec_for_sha1(const char *sha1_hex);
const Dsp54ImageSpec *dsp54_image_custom_spec(Dsp54RfProtocol protocol);
int dsp54_image_is_selectable(Dsp54ImageId id);

/*
 * Resolve a typed profile default or an optional DSP54_IMAGE path. An empty
 * override has the same meaning as no override and uses default_image. A
 * nonempty path must be a catalog path or a verified absolute path resolving
 * to one of the catalog paths/aliases; no basename or backend inference is
 * performed. The returned spec is immutable catalog storage owned by this TU.
 */
Dsp54ImageResolution dsp54_image_resolve(
    const Dsp54ImageProfileBinding *binding,
    const char *override_path,
    Dsp54ImageHostEvidence evidence);
const char *dsp54_image_resolve_error_name(Dsp54ImageResolveError error);

size_t dsp54_image_alias_count(void);
const Dsp54ImageAlias *dsp54_image_alias_at(size_t index);

#ifdef __cplusplus
}
#endif

#endif /* DCT3_DSP_IMAGE_CATALOG_H */
