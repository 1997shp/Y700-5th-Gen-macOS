// SPDX-License-Identifier: BSD-2-Clause-Patent
// Baldur Metal compute workloads and legacy FMA duty-cycle stress.
#import <CommonCrypto/CommonDigest.h>
#import <Foundation/Foundation.h>
#import <IOKit/IOKitLib.h>
#import <Metal/Metal.h>
#import <dispatch/dispatch.h>
#import <objc/runtime.h>
#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

enum {
    DepthwiseSide = 512,
    DepthwiseChannels = 4,
    NBodyCount = 2048,
    FmaCount = 262144,
    FmaLoops = 512,
    FmaPatterns = 256,
    Float4 = 4,
    CheckedThreadsPerGroup = 64,
    CheckedDispatches = 300,
    // The benchmark specification gives dispatch_group_wait one 10 s budget for commit and completion.
    DispatchDeadlineSeconds = 10,
};

#define INPUT_SEED UINT32_C(0xc001d00d)
#define NBODY_SOFTENING 0.03125f
#define NBODY_DT_SQUARED 0.000244140625f

typedef enum { Depthwise, NBody, Fma, WorkloadCount } Workload;

static const char *const workload_names[] = {"depthwise", "nbody", "fma"};
static NSString *const function_names[] = {@"baldur_depthwise", @"baldur_nbody", @"fma_stress"};
static const NSUInteger grid_widths[] = {
    DepthwiseSide * DepthwiseSide * DepthwiseChannels, NBodyCount, FmaCount,
};

static uint64_t monotonic_ns(void) {
    return clock_gettime_nsec_np(CLOCK_MONOTONIC);
}

static double now_sec(void) {
    return (double)monotonic_ns() * 1e-9;
}

static Workload parse_workload(const char *name) {
    for (Workload i = 0; i < WorkloadCount; i++) {
        if (strcmp(name, workload_names[i]) == 0) return i;
    }
    return WorkloadCount;
}

static NSString *fma_source(int inner_loops) {
    return [NSString stringWithFormat:
            @"#include <metal_stdlib>\n"
            @"using namespace metal;\n"
            @"kernel void fma_stress(device float4 *buf [[buffer(0)]], uint id [[thread_position_in_grid]]) {\n"
            @"  float4 a = float4(1.0001f + float(id & 255) * 0.0001f, 1.0002f, 1.0003f, 1.0004f);\n"
            @"  float4 b = float4(0.9999f, 0.9998f, 0.9997f, 0.9996f);\n"
            @"  float4 c = float4(0.0001f, 0.0002f, 0.0003f, 0.0004f);\n"
            @"  for (int i = 0; i < %d; i++) {\n"
            @"    a = fma(a, b, c); a = fma(a, b, c); a = fma(a, b, c); a = fma(a, b, c);\n"
            @"  }\n"
            @"  buf[id] = a;\n"
            @"}\n", inner_loops];
}

static NSString *workload_source(Workload workload) {
    switch (workload) {
        case Depthwise:
            return [NSString stringWithFormat:
                @"#include <metal_stdlib>\n"
                @"using namespace metal;\n"
                @"kernel void baldur_depthwise(device float *out [[buffer(0)]],\n"
                @"                            device const float *input [[buffer(1)]],\n"
                @"                            device const float *weights [[buffer(2)]],\n"
                @"                            uint id [[thread_position_in_grid]]) {\n"
                @"  const uint side = %d, padded = side + 2;\n"
                @"  uint channel = id / (side * side);\n"
                @"  uint y = (id / side) %% side, x = id %% side;\n"
                @"  uint base = (channel * padded + y) * padded + x;\n"
                @"  float v = 0.0f;\n"
                @"  for (uint ky = 0; ky < 3; ky++)\n"
                @"    for (uint kx = 0; kx < 3; kx++)\n"
                @"      v = fma(input[base + ky * padded + kx], weights[channel * 9 + ky * 3 + kx], v);\n"
                @"  out[id] = v;\n"
                @"}\n", DepthwiseSide];
        case NBody:
            return [NSString stringWithFormat:
                @"#include <metal_stdlib>\n"
                @"using namespace metal;\n"
                @"kernel void baldur_nbody(device float4 *out [[buffer(0)]],\n"
                @"                        device const float4 *bodies [[buffer(1)]],\n"
                @"                        uint id [[thread_position_in_grid]]) {\n"
                @"  float4 origin = bodies[id];\n"
                @"  float3 a(0.0f);\n"
                @"  for (uint i = 0; i < %d; i++) {\n"
                @"    float4 body = bodies[i];\n"
                @"    float3 d = body.xyz - origin.xyz;\n"
                @"    float inv = rsqrt(dot(d, d) + %.12gf);\n"
                @"    a = fma(d, float3(body.w * inv * inv * inv), a);\n"
                @"  }\n"
                @"  out[id] = float4(fma(a, float3(%.12gf), origin.xyz), origin.w);\n"
                @"}\n", NBodyCount, NBODY_SOFTENING, NBODY_DT_SQUARED];
        case Fma:
            return fma_source(FmaLoops);
        case WorkloadCount:
            return nil;
    }
}

typedef struct {
    const char *bundle;
    const char *bundle_sha256;
    const char *metallib;
    const char *metallib_sha256;
    Workload workload;
} CheckedOptions;

static BOOL valid_sha256(const char *sha) {
    return sha && strlen(sha) == 64 && strspn(sha, "0123456789abcdefABCDEF") == 64;
}

static BOOL parse_checked_options(int argc, const char **argv, CheckedOptions *options) {
    const char *workload = NULL, *dispatches = NULL;
    struct {
        const char *flag;
        const char **value;
    } flags[] = {
        {"--bundle", &options->bundle},
        {"--bundle-sha256", &options->bundle_sha256},
        {"--metallib", &options->metallib},
        {"--metallib-sha256", &options->metallib_sha256},
        {"--workload", &workload},
        {"--dispatches", &dispatches},
    };
    if ((size_t)argc != 1 + 2 * (sizeof flags / sizeof flags[0])) return NO;
    for (int i = 1; i < argc; i += 2) {
        const char **value = NULL;
        for (size_t j = 0; j < sizeof flags / sizeof flags[0]; j++) {
            if (strcmp(argv[i], flags[j].flag) == 0) {
                value = flags[j].value;
                break;
            }
        }
        if (!value || *value || !argv[i + 1][0]) return NO;
        *value = argv[i + 1];
    }
    options->workload = parse_workload(workload);
    return options->workload < WorkloadCount && strcmp(dispatches, "300") == 0 &&
        valid_sha256(options->bundle_sha256) && valid_sha256(options->metallib_sha256);
}

static NSString *resolved_path(const char *path) {
    char resolved[PATH_MAX];
    return path && path[0] == '/' && realpath(path, resolved) ? [NSString stringWithUTF8String:resolved] : nil;
}

static NSString *explicit_path(const char *path) {
    NSString *resolved = resolved_path(path);
    return [resolved isEqualToString:[NSString stringWithUTF8String:path]] ? resolved : nil;
}

static NSData *read_regular_file(NSString *path) {
    if (!path) return nil;
    NSDictionary *attrs = [[NSFileManager defaultManager] attributesOfItemAtPath:path error:NULL];
    if (![attrs[NSFileType] isEqualToString:NSFileTypeRegular] ||
        [attrs fileSize] == 0 || [attrs fileSize] > UINT32_MAX) return nil;
    return [NSData dataWithContentsOfFile:path options:0 error:NULL];
}

static NSString *sha256(NSData *bytes) {
    if (!bytes.length || bytes.length > UINT32_MAX) return nil;
    unsigned char digest[CC_SHA256_DIGEST_LENGTH];
    CC_SHA256(bytes.bytes, (CC_LONG)bytes.length, digest);
    char hex[CC_SHA256_DIGEST_LENGTH * 2 + 1];
    for (size_t i = 0; i < sizeof digest; i++) snprintf(hex + 2 * i, 3, "%02x", (unsigned)digest[i]);
    return [NSString stringWithUTF8String:hex];
}

static BOOL matches_attestation(NSString *hash, const char *expected) {
    return hash && [hash caseInsensitiveCompare:[NSString stringWithUTF8String:expected]] == NSOrderedSame;
}

@protocol BaldurBenchDeviceFactory
- (instancetype)initWithAcceleratorPort:(io_service_t)port;
@end

static id<MTLDevice> load_checked_device(const CheckedOptions *options, NSMutableDictionary *provenance) {
    NSString *path = explicit_path(options->bundle);
    NSBundle *bundle = path ? [NSBundle bundleWithPath:path] : nil;
    if (![bundle.bundleIdentifier isEqualToString:@"org.iceland.NMAdrenoMetal"] ||
        objc_lookUpClass("NMAdrenoMetalDevice")) {
        fprintf(stderr, "Checked benchmark requires a canonical, unloaded NMAdrenoMetal bundle\n");
        return nil;
    }
    NSString *executable = resolved_path(bundle.executablePath.fileSystemRepresentation);
    NSString *hash = sha256(read_regular_file(executable));
    if (![executable hasPrefix:[path stringByAppendingString:@"/"]] ||
        !matches_attestation(hash, options->bundle_sha256)) {
        fprintf(stderr, "Bundle executable path or SHA-256 attestation failed\n");
        return nil;
    }

    NSError *error = nil;
    if (![bundle loadAndReturnError:&error]) {
        fprintf(stderr, "Bundle load failed: %s\n", error.localizedDescription.UTF8String ?: "unknown error");
        return nil;
    }
    Class provider = bundle.principalClass;
    NSString *image = provider ? resolved_path(class_getImageName(provider)) : nil;
    if (!provider || provider != objc_lookUpClass("NMAdrenoMetalDevice") ||
        ![provider instancesRespondToSelector:@selector(initWithAcceleratorPort:)] ||
        ![image isEqualToString:executable] || ![sha256(read_regular_file(image)) isEqualToString:hash]) {
        fprintf(stderr, "Loaded bundle provider class image or SHA-256 attestation failed\n");
        return nil;
    }

    io_service_t port = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("AGXAccelerator"));
    if (!port) {
        fprintf(stderr, "No AGXAccelerator service for explicit Metal device\n");
        return nil;
    }
    id<BaldurBenchDeviceFactory> factory = [provider alloc];
    id<MTLDevice> device = (id<MTLDevice>)[factory initWithAcceleratorPort:port];
    IOObjectRelease(port);
    if (!device || !device.name.length) {
        fprintf(stderr, "Explicit Metal device initialization failed\n");
        return nil;
    }
    [provenance addEntriesFromDictionary:@{
        @"bundle_path": path, @"executable_path": image, @"bundle_sha256": hash,
        @"bundle_id": bundle.bundleIdentifier, @"device_name": device.name,
    }];
    return device;
}

static float seeded_float(uint32_t *state) {
    uint32_t value = *state;
    value ^= value << 13;
    value ^= value >> 17;
    value ^= value << 5;
    *state = value;
    return (float)(value >> 8) * 0x1p-23f - 1.0f;
}

static void prepare_depthwise(float *input, float *weights, float *reference) {
    const size_t padded = DepthwiseSide + 2;
    uint32_t seed = INPUT_SEED;
    memset(input, 0, DepthwiseChannels * padded * padded * sizeof *input);
    for (size_t c = 0; c < DepthwiseChannels; c++) {
        for (size_t y = 0; y < DepthwiseSide; y++) {
            for (size_t x = 0; x < DepthwiseSide; x++) {
                input[(c * padded + y + 1) * padded + x + 1] = seeded_float(&seed);
            }
        }
        for (size_t k = 0; k < 9; k++) weights[c * 9 + k] = seeded_float(&seed) * 0.5f;
    }
    for (size_t c = 0; c < DepthwiseChannels; c++) {
        for (size_t y = 0; y < DepthwiseSide; y++) {
            for (size_t x = 0; x < DepthwiseSide; x++) {
                double sum = 0;
                for (size_t ky = 0; ky < 3; ky++) {
                    for (size_t kx = 0; kx < 3; kx++) {
                        size_t i = (c * padded + y + ky) * padded + x + kx;
                        sum += (double)input[i] * weights[c * 9 + ky * 3 + kx];
                    }
                }
                reference[(c * DepthwiseSide + y) * DepthwiseSide + x] = (float)sum;
            }
        }
    }
}

static void prepare_nbody(float *bodies, float *reference) {
    uint32_t seed = INPUT_SEED;
    for (size_t i = 0; i < NBodyCount; i++) {
        float *body = bodies + i * Float4;
        for (size_t axis = 0; axis < 3; axis++) body[axis] = seeded_float(&seed);
        body[3] = 0.75f + seeded_float(&seed) * 0.25f;
    }
    // The bodies start at rest. The fourth component carries the unchanged mass.
    for (size_t i = 0; i < NBodyCount; i++) {
        const float *origin = bodies + i * Float4;
        double a[3] = {0};
        for (size_t j = 0; j < NBodyCount; j++) {
            const float *body = bodies + j * Float4;
            double dx = (double)body[0] - origin[0];
            double dy = (double)body[1] - origin[1];
            double dz = (double)body[2] - origin[2];
            double r2 = dx * dx + dy * dy + dz * dz + NBODY_SOFTENING;
            double scale = body[3] / (r2 * sqrt(r2));
            a[0] += dx * scale;
            a[1] += dy * scale;
            a[2] += dz * scale;
        }
        float *out = reference + i * Float4;
        for (size_t axis = 0; axis < 3; axis++) out[axis] = (float)(origin[axis] + a[axis] * NBODY_DT_SQUARED);
        out[3] = origin[3];
    }
}

static float unfused_madf(float a, float b, float c) {
    // Force an IEEE-754 FP32 rounding boundary between multiply and add so Clang/GCC
    // cannot contract (a * b) + c back into hardware fmadd; matches Adreno mad.f32.
    volatile float prod = a * b;
    return prod + c;
}

static void prepare_fma_model(float *reference, BOOL unfused) {
    float patterns[FmaPatterns][Float4];
    const float b[Float4] = {0.9999f, 0.9998f, 0.9997f, 0.9996f};
    const float c[Float4] = {0.0001f, 0.0002f, 0.0003f, 0.0004f};
    for (size_t pattern = 0; pattern < FmaPatterns; pattern++) {
        float a[Float4] = {1.0001f + (float)pattern * 0.0001f, 1.0002f, 1.0003f, 1.0004f};
        for (size_t lane = 0; lane < Float4; lane++) {
            for (size_t i = 0; i < FmaLoops * 4; i++) {
                a[lane] = unfused ? unfused_madf(a[lane], b[lane], c[lane])
                                  : fmaf(a[lane], b[lane], c[lane]);
            }
            patterns[pattern][lane] = a[lane];
        }
    }
    for (size_t i = 0; i < FmaCount; i += FmaPatterns) {
        memcpy(reference + i * Float4, patterns, sizeof patterns);
    }
}

static void prepare_fma(float *reference) {
    prepare_fma_model(reference, NO);
}

static BOOL prepare_inputs(Workload workload, id<MTLDevice> device, float *reference,
                           id<MTLBuffer> __strong inputs[2]) {
    switch (workload) {
        case Depthwise: {
            const size_t padded = DepthwiseSide + 2;
            inputs[0] = [device newBufferWithLength:DepthwiseChannels * padded * padded * sizeof(float)
                                           options:MTLResourceStorageModeShared];
            inputs[1] = [device newBufferWithLength:DepthwiseChannels * 9 * sizeof(float)
                                           options:MTLResourceStorageModeShared];
            if (!inputs[0].contents || !inputs[1].contents) return NO;
            prepare_depthwise(inputs[0].contents, inputs[1].contents, reference);
            return YES;
        }
        case NBody:
            inputs[0] = [device newBufferWithLength:NBodyCount * Float4 * sizeof(float)
                                           options:MTLResourceStorageModeShared];
            if (!inputs[0].contents) return NO;
            prepare_nbody(inputs[0].contents, reference);
            return YES;
        case Fma:
            prepare_fma(reference);
            return YES;
        case WorkloadCount:
            return NO;
    }
}

static size_t invalid_outputs(const float *output, const float *reference, size_t count, size_t *first) {
    size_t invalid = 0;
    *first = count;
    for (size_t i = 0; i < count; i++) {
        double expected = reference[i], observed = output[i];
        if (!isfinite(expected) || !isfinite(observed) ||
            fabs(observed - expected) > 1e-5 + 1e-4 * fabs(expected)) {
            if (!invalid) *first = i;
            invalid++;
        }
    }
    return invalid;
}

typedef struct {
    uint64_t submit_ns;
    uint64_t complete_ns;
} DispatchTiming;

typedef struct {
    DispatchTiming timings[CheckedDispatches];
    unsigned completed;
    unsigned validated;
    NSUInteger outputs_per_dispatch;
} CheckedRun;

typedef struct {
    const char *stage;
    unsigned dispatch;
    int rc;
    size_t invalid_outputs;
    size_t first_invalid;
} CheckedFailure;

static int finish_checked(NSDictionary *metadata, const CheckedRun *run, const CheckedFailure *failure) {
    NSMutableArray *completions = [NSMutableArray arrayWithCapacity:run->completed];
    for (unsigned i = 0; i < run->completed; i++) {
        DispatchTiming t = run->timings[i];
        [completions addObject:@{
            @"submit_ns": @(t.submit_ns), @"complete_ns": @(t.complete_ns),
            @"duration_ns": @(t.complete_ns - t.submit_ns),
            @"validated_outputs": @(i < run->validated ? run->outputs_per_dispatch : 0),
        }];
    }
    NSMutableDictionary *result = [metadata mutableCopy];
    result[@"dispatches"] = @(run->completed);
    result[@"validated_outputs"] = @(run->validated * run->outputs_per_dispatch);
    result[@"completions"] = completions;
    if (run->completed) {
        result[@"warm_start_ns"] = @(run->timings[0].submit_ns);
        result[@"warm_end_ns"] = @(run->timings[run->completed - 1].complete_ns);
    }
    if (failure) {
        NSMutableDictionary *details = [@{
            @"stage": @(failure->stage), @"dispatch": @(failure->dispatch), @"rc": @(failure->rc),
        } mutableCopy];
        if (failure->invalid_outputs) {
            details[@"invalid_outputs"] = @(failure->invalid_outputs);
            details[@"first_invalid"] = @(failure->first_invalid);
        }
        result[@"failure"] = details;
    }
    NSData *json = [NSJSONSerialization dataWithJSONObject:result options:0 error:NULL];
    BOOL written = json && fwrite(json.bytes, 1, json.length, stdout) == json.length && putchar('\n') != EOF;
    if (fflush(stdout) || !written) {
        fprintf(stderr, "Checked benchmark report write failed\n");
        return failure ? failure->rc : 6;
    }
    return failure ? failure->rc : 0;
}

typedef enum { DispatchCompleted, DispatchFailed, DispatchTimedOut } CheckedSubmission;

static CheckedSubmission submit_checked(__unsafe_unretained id<MTLCommandBuffer> command,
                                        dispatch_queue_t submit_queue, unsigned index, DispatchTiming *timing) {
    dispatch_group_t pending = dispatch_group_create();
    __block _Atomic uint64_t submit_ns = 0, complete_ns = 0;
    __block MTLCommandBufferStatus status = MTLCommandBufferStatusNotEnqueued;
    __block NSString *completion_error = nil;
    dispatch_group_enter(pending);

    const uint64_t timeout_ns = DispatchDeadlineSeconds * NSEC_PER_SEC;
    uint64_t queued_ns = monotonic_ns();
    dispatch_time_t deadline = dispatch_time(DISPATCH_TIME_NOW, timeout_ns);
    // Both provider calls run off the reporting thread so a stall cannot prevent it from exiting.
    dispatch_group_async(pending, submit_queue, ^{
        @autoreleasepool {
            [command addCompletedHandler:^(id<MTLCommandBuffer> completed) {
                uint64_t timestamp = monotonic_ns();
                status = completed.status;
                if (status == MTLCommandBufferStatusCompleted) {
                    atomic_store_explicit(&complete_ns, timestamp, memory_order_release);
                } else if (status == MTLCommandBufferStatusError) {
                    completion_error = completed.error.localizedDescription;
                }
                dispatch_group_leave(pending);
            }];
            atomic_store_explicit(&submit_ns, monotonic_ns(), memory_order_relaxed);
            [command commit];
        }
    });
    BOOL timed_out = dispatch_group_wait(pending, deadline) != 0;
    uint64_t finished = atomic_load_explicit(&complete_ns, memory_order_acquire);
    uint64_t submitted = atomic_load_explicit(&submit_ns, memory_order_relaxed);
    BOOL completed = submitted >= queued_ns && finished > submitted;
    BOOL late = completed && finished - queued_ns > timeout_ns;
    // The callback may succeed before a commit that never returns. Keep that timing.
    if (completed && !late) *timing = (DispatchTiming){.submit_ns = submitted, .complete_ns = finished};
    if (timed_out || late) return DispatchTimedOut;
    if (!completed) {
        fprintf(stderr, "GPU dispatch %u failed: status=%ld %s\n", index, (long)status,
                completion_error.UTF8String ?: "invalid completion");
        return DispatchFailed;
    }
    return DispatchCompleted;
}

static int run_checked(const CheckedOptions *options) {
    NSString *metallib_path = explicit_path(options->metallib);
    NSData *metallib_bytes = read_regular_file(metallib_path);
    NSString *metallib_hash = sha256(metallib_bytes);
    if (metallib_bytes.length < 4 || memcmp(metallib_bytes.bytes, "MTLB", 4) != 0 ||
        !matches_attestation(metallib_hash, options->metallib_sha256)) {
        fprintf(stderr, "Checked benchmark requires a canonical MTLB file with a valid SHA-256 attestation\n");
        return 65;
    }

    NSMutableDictionary *provenance = [@{
        @"metallib_path": metallib_path, @"metallib_sha256": metallib_hash,
    } mutableCopy];
    id<MTLDevice> device = load_checked_device(options, provenance);
    if (!device) return 66;

    Workload workload = options->workload;
    NSString *name = function_names[workload];
    dispatch_data_t data = dispatch_data_create(metallib_bytes.bytes, metallib_bytes.length,
                                                dispatch_get_global_queue(QOS_CLASS_DEFAULT, 0),
                                                DISPATCH_DATA_DESTRUCTOR_DEFAULT);
    NSError *error = nil;
    uint64_t load_start = monotonic_ns();
    id<MTLLibrary> library = [device newLibraryWithData:data error:&error];
    uint64_t load_ns = monotonic_ns() - load_start;
    if (!library || ![library.functionNames isEqualToArray:@[name]]) {
        fprintf(stderr, "Metallib load or function check failed: %s\n",
                error.localizedDescription.UTF8String ?: "unexpected function list");
        return 2;
    }
    id<MTLFunction> function = [library newFunctionWithName:name];
    if (function.functionType != MTLFunctionTypeKernel) {
        fprintf(stderr, "Metallib is missing the expected compute function\n");
        return 2;
    }

    error = nil;
    uint64_t pso_start = monotonic_ns();
    id<MTLComputePipelineState> pso = [device newComputePipelineStateWithFunction:function error:&error];
    uint64_t pso_end = monotonic_ns();

    NSUInteger grid_width = grid_widths[workload];
    NSUInteger output_count = grid_width * (workload == Depthwise ? 1 : Float4);
    NSArray *dimensions;
    switch (workload) {
        case Depthwise: dimensions = @[@(DepthwiseSide), @(DepthwiseSide), @(DepthwiseChannels)]; break;
        case NBody: dimensions = @[@(NBodyCount)]; break;
        case Fma: dimensions = @[@(FmaCount), @(Float4)]; break;
        case WorkloadCount: return 64;
    }
    NSDictionary *metadata = @{
        @"schema": @1, @"pid": @(getpid()), @"provenance": provenance,
        @"workload": @(workload_names[workload]), @"function": name, @"dimensions": dimensions,
        @"seed": @(workload == Fma ? 0 : INPUT_SEED), @"fma_loops": @(workload == Fma ? FmaLoops : 0),
        @"grid": @[@(grid_width), @1, @1], @"threadgroup": @[@(CheckedThreadsPerGroup), @1, @1],
        @"outputs_per_dispatch": @(output_count),
        @"clock": @"CLOCK_MONOTONIC", @"cache_counter_source": @"nmv2-air-cache",
        @"metallib_load_ns": @(load_ns), @"first_pso_ns": @(pso_end - pso_start),
        @"first_pso_start_ns": @(pso_start), @"first_pso_end_ns": @(pso_end),
    };
    CheckedRun run = {.outputs_per_dispatch = output_count};
    if (!pso || pso.maxTotalThreadsPerThreadgroup < CheckedThreadsPerGroup ||
        device.maxThreadsPerThreadgroup.width < CheckedThreadsPerGroup) {
        fprintf(stderr, "PSO creation or fixed threadgroup check failed: %s\n",
                error.localizedDescription.UTF8String ?: "insufficient threadgroup width");
        return finish_checked(metadata, &run, &(CheckedFailure){.stage = "pso", .rc = 3});
    }

    NSUInteger output_bytes = output_count * sizeof(float);
    NSMutableData *expected = [NSMutableData dataWithLength:output_bytes];
    NSMutableData *expected_unfused = workload == Fma ? [NSMutableData dataWithLength:output_bytes] : nil;
    id<MTLBuffer> output = [device newBufferWithLength:output_bytes options:MTLResourceStorageModeShared];
    id<MTLBuffer> inputs[2] = {nil, nil};
    id<MTLCommandQueue> queue = [device newCommandQueue];
    dispatch_queue_t submit_queue = dispatch_queue_create("baldur.gpu-bench.submit", DISPATCH_QUEUE_SERIAL);
    if (!expected || (workload == Fma && !expected_unfused) || !output.contents || !queue || !submit_queue ||
        !prepare_inputs(workload, device, expected.mutableBytes, inputs)) {
        fprintf(stderr, "Checked workload buffer or queue allocation failed\n");
        return finish_checked(metadata, &run, &(CheckedFailure){.stage = "setup", .rc = 3});
    }
    if (expected_unfused) prepare_fma_model(expected_unfused.mutableBytes, YES);

    for (unsigned i = 0; i < CheckedDispatches; i++) {
        @autoreleasepool {
            // Poison every FP32 output with NaN so stale or unwritten results fail validation.
            memset(output.contents, 0xff, output_bytes);
            // Keep the command alive through the report and _Exit if the submit worker stalls.
            __attribute__((objc_precise_lifetime)) id<MTLCommandBuffer> command = [queue commandBuffer];
            id<MTLComputeCommandEncoder> encoder = [command computeCommandEncoder];
            if (!encoder) {
                fprintf(stderr, "GPU dispatch %u encoder creation failed\n", i + 1);
                return finish_checked(metadata, &run, &(CheckedFailure){.stage = "encoder", .dispatch = i + 1, .rc = 4});
            }
            [encoder setComputePipelineState:pso];
            [encoder setBuffer:output offset:0 atIndex:0];
            for (NSUInteger j = 0; j < 2; j++) {
                if (inputs[j]) [encoder setBuffer:inputs[j] offset:0 atIndex:j + 1];
            }
            [encoder dispatchThreads:MTLSizeMake(grid_width, 1, 1)
                threadsPerThreadgroup:MTLSizeMake(CheckedThreadsPerGroup, 1, 1)];
            [encoder endEncoding];
            CheckedSubmission submission = submit_checked(command, submit_queue, i + 1, &run.timings[i]);
            if (run.timings[i].complete_ns) run.completed++;
            if (submission == DispatchTimedOut) {
                fprintf(stderr, "GPU dispatch %u timed out after %d s\n", i + 1, DispatchDeadlineSeconds);
                int rc = finish_checked(metadata, &run, &(CheckedFailure){.stage = "timeout", .dispatch = i + 1, .rc = 4});
                fflush(stderr);
                _Exit(rc);
            }
            if (submission == DispatchFailed) {
                return finish_checked(metadata, &run, &(CheckedFailure){.stage = "completion", .dispatch = i + 1, .rc = 4});
            }

            size_t first;
            size_t invalid = invalid_outputs(output.contents, expected.bytes, output_count, &first);
            if (invalid && expected_unfused) {
                size_t unfused_first;
                size_t unfused_invalid = invalid_outputs(output.contents, expected_unfused.bytes, output_count, &unfused_first);
                if (unfused_invalid < invalid) {
                    invalid = unfused_invalid;
                    first = unfused_first;
                }
            }
            if (invalid) {
                fprintf(stderr, "GPU dispatch %u: %zu/%lu invalid outputs (first index %zu)\n",
                        i + 1, invalid, (unsigned long)output_count, first);
                return finish_checked(metadata, &run, &(CheckedFailure){
                    .stage = "validation", .dispatch = i + 1, .rc = 5, .invalid_outputs = invalid, .first_invalid = first,
                });
            }
            run.validated++;
        }
    }

    return finish_checked(metadata, &run, NULL);
}

static int run_legacy(int secs, int sleep_ms, int inner_loops) {
    id<MTLDevice> dev = MTLCreateSystemDefaultDevice();
    if (!dev) { fprintf(stderr, "No Metal device\n"); return 1; }

    NSError *err = nil;
    id<MTLLibrary> lib = [dev newLibraryWithSource:fma_source(inner_loops) options:nil error:&err];
    if (!lib) { fprintf(stderr, "Metal compile err: %s\n", [[err localizedDescription] UTF8String]); return 2; }
    id<MTLFunction> fn = [lib newFunctionWithName:@"fma_stress"];
    id<MTLComputePipelineState> pso = [dev newComputePipelineStateWithFunction:fn error:&err];
    if (!pso) { fprintf(stderr, "PSO err: %s\n", [[err localizedDescription] UTF8String]); return 3; }

    const NSUInteger nElem = FmaCount; // 256K float4 = 4 MiB
    id<MTLBuffer> buf = [dev newBufferWithLength:nElem * 16 options:MTLResourceStorageModeShared];
    id<MTLCommandQueue> q = [dev newCommandQueue];
    NSUInteger tg = pso.maxTotalThreadsPerThreadgroup;
    if (!buf || !q || !tg) {
        fprintf(stderr, "FMA buffer, queue or threadgroup setup failed\n");
        return 3;
    }
    if (tg > 256) tg = 256;

    double t0 = now_sec(), t_end = t0 + secs;
    uint64_t dispatches = 0;
    const struct timespec delay = {.tv_sec = sleep_ms / 1000, .tv_nsec = (sleep_ms % 1000) * 1000000L};
    while (now_sec() < t_end) {
        @autoreleasepool {
            id<MTLCommandBuffer> cb = [q commandBuffer];
            id<MTLComputeCommandEncoder> enc = [cb computeCommandEncoder];
            if (!enc) {
                fprintf(stderr, "FMA encoder creation failed\n");
                return 4;
            }
            [enc setComputePipelineState:pso];
            [enc setBuffer:buf offset:0 atIndex:0];
            [enc dispatchThreads:MTLSizeMake(nElem, 1, 1) threadsPerThreadgroup:MTLSizeMake(tg, 1, 1)];
            [enc endEncoding];
            [cb commit];
            [cb waitUntilCompleted];
            if (cb.status != MTLCommandBufferStatusCompleted) {
                fprintf(stderr, "GPU cmd err: %ld\n", (long)cb.status);
                return 4;
            }
            dispatches++;
        }
        if (sleep_ms > 0) nanosleep(&delay, NULL);
    }
    double dt = now_sec() - t0;
    // nElem * inner_loops * 4 fmas * 4 lanes * 2 flops
    double flops = (double)dispatches * (double)nElem * (double)inner_loops * 32.0;
    printf("GPU_BENCH dev=\"%s\" secs=%.2f sleep_ms=%d dispatches=%llu gflops=%.1f\n",
           [[dev name] UTF8String], dt, sleep_ms, (unsigned long long)dispatches, flops / dt / 1e9);
    return 0;
}

static int usage(const char *name) {
    fprintf(stderr,
            "Usage: %s [seconds [sleep_ms [inner_loops]]]\n"
            "       %s --emit-msl depthwise|nbody|fma\n"
            "       %s --bundle PATH --bundle-sha256 HEX --metallib PATH --metallib-sha256 HEX "
            "--workload depthwise|nbody|fma --dispatches 300\n", name, name, name);
    return 64;
}

int main(int argc, const char **argv) {
    @autoreleasepool {
        if (argc > 1 && strcmp(argv[1], "--emit-msl") == 0) {
            Workload workload = argc == 3 ? parse_workload(argv[2]) : WorkloadCount;
            if (workload == WorkloadCount) return usage(argv[0]);
            return fputs(workload_source(workload).UTF8String, stdout) == EOF || fflush(stdout) != 0;
        }
        for (int i = 1; i < argc; i++) {
            if (strncmp(argv[i], "--", 2) == 0) {
                CheckedOptions options = {0};
                if (!parse_checked_options(argc, argv, &options)) return usage(argv[0]);
                return run_checked(&options);
            }
        }
        if (argc > 4) return usage(argv[0]);
        int legacy[] = {10, 0, FmaLoops};
        for (int i = 1; i < argc; i++) {
            char *end;
            errno = 0;
            long value = strtol(argv[i], &end, 10);
            if (end == argv[i] || *end || errno || value < INT_MIN || value > INT_MAX) return usage(argv[0]);
            legacy[i - 1] = (int)value;
        }
        if (legacy[0] <= 0 || legacy[1] < 0 || legacy[2] <= 0) return usage(argv[0]);
        return run_legacy(legacy[0], legacy[1], legacy[2]);
    }
}
