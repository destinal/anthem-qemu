// SPDX-License-Identifier: MIT
// vktest: a small headless Vulkan check for Venus. No window system needed.
//   vktest info                      device, driver, memory types
//   vktest compute                   SAXPY (checked on the CPU) + an FMA throughput run (GFLOPS)
//   vktest render OUT.ppm            offscreen render, checksum of the pixels, PPM written, then a frame-rate run
//   vktest xfer                      host-visible buffer upload/readback speed (the Venus blob path)
// VKTEST_DEVICE=N picks a device (default 0).
#include <vulkan/vulkan.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <time.h>

static const uint32_t saxpy_spv[] = {
#include "saxpy_comp.inc"
};
static const uint32_t flops_spv[] = {
#include "flops_comp.inc"
};
static const uint32_t vert_spv[] = {
#include "tri_vert.inc"
};
static const uint32_t frag_spv[] = {
#include "tri_frag.inc"
};

#define CK(x) do { VkResult r_ = (x); if (r_ != VK_SUCCESS) { fprintf(stderr, "FAIL %s = %d (line %d)\n", #x, r_, __LINE__); exit(1); } } while (0)

static VkInstance inst;
static VkPhysicalDevice pd;
static VkDevice dev;
static VkQueue q;
static uint32_t qf;
static VkPhysicalDeviceMemoryProperties mp;
static VkCommandPool pool;
static VkPhysicalDeviceProperties props;

static double now(void) { struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return t.tv_sec + t.tv_nsec * 1e-9; }

static void init(void) {
	VkApplicationInfo ai = { VK_STRUCTURE_TYPE_APPLICATION_INFO, .pApplicationName = "vktest", .apiVersion = VK_API_VERSION_1_1 };
	VkInstanceCreateInfo ic = { VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO, .pApplicationInfo = &ai };
	CK(vkCreateInstance(&ic, NULL, &inst));
	uint32_t n = 0;
	CK(vkEnumeratePhysicalDevices(inst, &n, NULL));
	if (!n) { fprintf(stderr, "FAIL no Vulkan devices\n"); exit(1); }
	VkPhysicalDevice pds[16];
	if (n > 16) n = 16;
	CK(vkEnumeratePhysicalDevices(inst, &n, pds));
	const char *e = getenv("VKTEST_DEVICE");
	uint32_t want = e ? (uint32_t)atoi(e) : 0;
	if (want >= n) want = 0;
	pd = pds[want];
	vkGetPhysicalDeviceMemoryProperties(pd, &mp);
	uint32_t nq = 0;
	vkGetPhysicalDeviceQueueFamilyProperties(pd, &nq, NULL);
	VkQueueFamilyProperties qp[16];
	if (nq > 16) nq = 16;
	vkGetPhysicalDeviceQueueFamilyProperties(pd, &nq, qp);
	qf = UINT32_MAX;
	for (uint32_t i = 0; i < nq; i++)
		if ((qp[i].queueFlags & (VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT)) == (VK_QUEUE_GRAPHICS_BIT | VK_QUEUE_COMPUTE_BIT)) { qf = i; break; }
	if (qf == UINT32_MAX) { fprintf(stderr, "FAIL no graphics+compute queue\n"); exit(1); }
	float prio = 1;
	VkDeviceQueueCreateInfo qc = { VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO, .queueFamilyIndex = qf, .queueCount = 1, .pQueuePriorities = &prio };
	VkDeviceCreateInfo dc = { VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO, .queueCreateInfoCount = 1, .pQueueCreateInfos = &qc };
	CK(vkCreateDevice(pd, &dc, NULL, &dev));
	vkGetDeviceQueue(dev, qf, 0, &q);
	VkCommandPoolCreateInfo pc = { VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO, .flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT, .queueFamilyIndex = qf };
	CK(vkCreateCommandPool(dev, &pc, NULL, &pool));
	vkGetPhysicalDeviceProperties(pd, &props);
	VkPhysicalDeviceProperties p = props;
	printf("device: %s (api %u.%u.%u, vendor 0x%04x, device 0x%04x)\n", p.deviceName, VK_API_VERSION_MAJOR(p.apiVersion),
	       VK_API_VERSION_MINOR(p.apiVersion), VK_API_VERSION_PATCH(p.apiVersion), p.vendorID, p.deviceID);
}

static uint32_t memtype(uint32_t bits, VkMemoryPropertyFlags want, VkMemoryPropertyFlags prefer) {
	for (uint32_t i = 0; i < mp.memoryTypeCount; i++)
		if ((bits & (1u << i)) && (mp.memoryTypes[i].propertyFlags & (want | prefer)) == (want | prefer)) return i;
	for (uint32_t i = 0; i < mp.memoryTypeCount; i++)
		if ((bits & (1u << i)) && (mp.memoryTypes[i].propertyFlags & want) == want) return i;
	fprintf(stderr, "FAIL no memory type 0x%x\n", want);
	exit(1);
}

typedef struct { VkBuffer b; VkDeviceMemory m; void *p; VkDeviceSize size; } Buf;

static Buf mkbuf(VkDeviceSize size, VkBufferUsageFlags use, VkMemoryPropertyFlags want, VkMemoryPropertyFlags prefer) {
	Buf b = { .size = size };
	VkBufferCreateInfo bc = { VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO, .size = size, .usage = use };
	CK(vkCreateBuffer(dev, &bc, NULL, &b.b));
	VkMemoryRequirements r;
	vkGetBufferMemoryRequirements(dev, b.b, &r);
	VkMemoryAllocateInfo mi = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .allocationSize = r.size, .memoryTypeIndex = memtype(r.memoryTypeBits, want, prefer) };
	CK(vkAllocateMemory(dev, &mi, NULL, &b.m));
	CK(vkBindBufferMemory(dev, b.b, b.m, 0));
	if (want & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) CK(vkMapMemory(dev, b.m, 0, VK_WHOLE_SIZE, 0, &b.p));
	return b;
}

static void freebuf(Buf *b) {
	if (b->p) vkUnmapMemory(dev, b->m);
	vkDestroyBuffer(dev, b->b, NULL);
	vkFreeMemory(dev, b->m, NULL);
}

static VkCommandBuffer cmdbegin(void) {
	VkCommandBufferAllocateInfo ai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, .commandPool = pool, .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, .commandBufferCount = 1 };
	VkCommandBuffer cb;
	CK(vkAllocateCommandBuffers(dev, &ai, &cb));
	VkCommandBufferBeginInfo bi = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
	CK(vkBeginCommandBuffer(cb, &bi));
	return cb;
}

static void submitwait(VkCommandBuffer cb) {
	VkFence f;
	VkFenceCreateInfo fc = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
	CK(vkCreateFence(dev, &fc, NULL, &f));
	VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &cb };
	CK(vkQueueSubmit(q, 1, &si, f));
	CK(vkWaitForFences(dev, 1, &f, VK_TRUE, UINT64_MAX));
	vkDestroyFence(dev, f, NULL);
}

static VkShaderModule shader(const uint32_t *code, size_t size) {
	VkShaderModuleCreateInfo sc = { VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO, .codeSize = size, .pCode = code };
	VkShaderModule m;
	CK(vkCreateShaderModule(dev, &sc, NULL, &m));
	return m;
}

static uint64_t fnv(const uint8_t *p, size_t n) {
	uint64_t h = 1469598103934665603ull;
	for (size_t i = 0; i < n; i++) { h ^= p[i]; h *= 1099511628211ull; }
	return h;
}

static int cmd_info(void) {
	for (uint32_t i = 0; i < mp.memoryTypeCount; i++)
		printf("memtype %u: heap %u flags 0x%x\n", i, mp.memoryTypes[i].heapIndex, mp.memoryTypes[i].propertyFlags);
	for (uint32_t i = 0; i < mp.memoryHeapCount; i++)
		printf("heap %u: %llu MiB flags 0x%x\n", i, (unsigned long long)(mp.memoryHeaps[i].size >> 20), mp.memoryHeaps[i].flags);
	return 0;
}

static int cmd_compute(void) {
	const uint32_t n = 1u << 24; // 16M floats, 64 MiB per buffer
	Buf x = mkbuf(n * 4ull, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
	Buf y = mkbuf(n * 4ull, VK_BUFFER_USAGE_STORAGE_BUFFER_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
	float *xs = x.p, *ys = y.p;
	for (uint32_t i = 0; i < n; i++) { xs[i] = (float)(i % 1000) * 0.5f; ys[i] = (float)(i % 777); }

	VkDescriptorSetLayoutBinding lb[2] = {
		{ 0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT },
		{ 1, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT },
	};
	VkDescriptorSetLayoutCreateInfo lc = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO, .bindingCount = 2, .pBindings = lb };
	VkDescriptorSetLayout dsl;
	CK(vkCreateDescriptorSetLayout(dev, &lc, NULL, &dsl));
	VkPushConstantRange pr = { VK_SHADER_STAGE_COMPUTE_BIT, 0, 12 };
	VkPipelineLayoutCreateInfo plc = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, .setLayoutCount = 1, .pSetLayouts = &dsl, .pushConstantRangeCount = 1, .pPushConstantRanges = &pr };
	VkPipelineLayout pl;
	CK(vkCreatePipelineLayout(dev, &plc, NULL, &pl));
	VkPipeline pipes[2];
	const uint32_t *codes[2] = { saxpy_spv, flops_spv };
	size_t sizes[2] = { sizeof saxpy_spv, sizeof flops_spv };
	for (int i = 0; i < 2; i++) {
		VkComputePipelineCreateInfo cc = { VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO,
			.stage = { VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_COMPUTE_BIT, .module = shader(codes[i], sizes[i]), .pName = "main" },
			.layout = pl };
		CK(vkCreateComputePipelines(dev, VK_NULL_HANDLE, 1, &cc, NULL, &pipes[i]));
	}
	VkDescriptorPoolSize ps = { VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 2 };
	VkDescriptorPoolCreateInfo dpc = { VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO, .maxSets = 1, .poolSizeCount = 1, .pPoolSizes = &ps };
	VkDescriptorPool dp;
	CK(vkCreateDescriptorPool(dev, &dpc, NULL, &dp));
	VkDescriptorSetAllocateInfo dai = { VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO, .descriptorPool = dp, .descriptorSetCount = 1, .pSetLayouts = &dsl };
	VkDescriptorSet ds;
	CK(vkAllocateDescriptorSets(dev, &dai, &ds));
	VkDescriptorBufferInfo bi[2] = { { x.b, 0, VK_WHOLE_SIZE }, { y.b, 0, VK_WHOLE_SIZE } };
	VkWriteDescriptorSet w[2] = {
		{ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 0, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bi[0] },
		{ VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET, .dstSet = ds, .dstBinding = 1, .descriptorCount = 1, .descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, .pBufferInfo = &bi[1] },
	};
	vkUpdateDescriptorSets(dev, 2, w, 0, NULL);

	// SAXPY, checked element by element (exact: a=2 and small integers/halves are exactly representable).
	struct { float a; uint32_t n; uint32_t iters; } pc = { 2.0f, n, 0 };
	VkCommandBuffer cb = cmdbegin();
	vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipes[0]);
	vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pl, 0, 1, &ds, 0, NULL);
	vkCmdPushConstants(cb, pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, 12, &pc);
	vkCmdDispatch(cb, (n + 255) / 256, 1, 1);
	CK(vkEndCommandBuffer(cb));
	double t0 = now();
	submitwait(cb);
	double t1 = now();
	uint32_t bad = 0;
	for (uint32_t i = 0; i < n; i++) {
		float want = 2.0f * ((float)(i % 1000) * 0.5f) + (float)(i % 777);
		if (ys[i] != want) { if (bad < 5) fprintf(stderr, "saxpy mismatch at %u: %f != %f\n", i, ys[i], want); bad++; }
	}
	printf("saxpy: n=%u %s (%u wrong), %.2f ms incl. submit\n", n, bad ? "FAIL" : "PASS", bad, (t1 - t0) * 1e3);

	// FMA throughput. Warm up once, then time several dispatches in one submit.
	// CPU devices (lavapipe) get fewer dispatches so a run stays under a minute.
	const uint32_t fn = 1u << 20, iters = 4096, reps = props.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU ? 2 : 64;
	pc.n = fn; pc.iters = iters;
	vkResetCommandBuffer(cb, 0);
	VkCommandBufferBeginInfo bb = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
	CK(vkBeginCommandBuffer(cb, &bb));
	vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipes[1]);
	vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pl, 0, 1, &ds, 0, NULL);
	vkCmdPushConstants(cb, pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, 12, &pc);
	vkCmdDispatch(cb, fn / 256, 1, 1);
	CK(vkEndCommandBuffer(cb));
	submitwait(cb);
	vkResetCommandBuffer(cb, 0);
	CK(vkBeginCommandBuffer(cb, &bb));
	vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pipes[1]);
	vkCmdBindDescriptorSets(cb, VK_PIPELINE_BIND_POINT_COMPUTE, pl, 0, 1, &ds, 0, NULL);
	vkCmdPushConstants(cb, pl, VK_SHADER_STAGE_COMPUTE_BIT, 0, 12, &pc);
	for (uint32_t r = 0; r < reps; r++) vkCmdDispatch(cb, fn / 256, 1, 1);
	CK(vkEndCommandBuffer(cb));
	t0 = now();
	submitwait(cb);
	t1 = now();
	// Check against the same recurrence on the CPU (tolerance: the GPU may or may not fuse identically).
	bad = 0;
	for (uint32_t i = 0; i < fn; i += 4099) {
		float v[8], s = 0;
		v[0] = (float)(i & 255u) * 0.001f;
		for (int k = 1; k < 8; k++) v[k] = v[0] + 0.1f * k;
		for (uint32_t k = 0; k < iters; k++) for (int j = 0; j < 8; j++) v[j] = fmaf(v[j], 0.999f, 0.0001f);
		for (int j = 0; j < 8; j++) s += v[j];
		if (fabsf(ys[i] - s) > 1e-3f * fabsf(s) + 1e-5f) { if (bad < 5) fprintf(stderr, "fma mismatch at %u: %f != %f\n", i, ys[i], s); bad++; }
	}
	double flop = (double)fn * iters * 8 * 2 * reps;
	printf("fma: %s (%u wrong of %u checked), %.1f GFLOPS (%.2f ms for %u dispatches)\n", bad ? "FAIL" : "PASS", bad, (fn + 4098) / 4099,
	       flop / (t1 - t0) / 1e9, (t1 - t0) * 1e3, reps);
	freebuf(&x);
	freebuf(&y);
	return 0;
}

static int cmd_render(const char *out) {
	const uint32_t W = 1024, H = 768;
	const char *te = getenv("VKTEST_TRIS");
	const uint32_t tris = te ? (uint32_t)atoi(te) : 2000;
	VkImageCreateInfo ic = { VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO, .imageType = VK_IMAGE_TYPE_2D, .format = VK_FORMAT_R8G8B8A8_UNORM,
		.extent = { W, H, 1 }, .mipLevels = 1, .arrayLayers = 1, .samples = VK_SAMPLE_COUNT_1_BIT, .tiling = VK_IMAGE_TILING_OPTIMAL,
		.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT, .initialLayout = VK_IMAGE_LAYOUT_UNDEFINED };
	VkImage img;
	CK(vkCreateImage(dev, &ic, NULL, &img));
	VkMemoryRequirements r;
	vkGetImageMemoryRequirements(dev, img, &r);
	VkMemoryAllocateInfo mi = { VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO, .allocationSize = r.size, .memoryTypeIndex = memtype(r.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, 0) };
	VkDeviceMemory im;
	CK(vkAllocateMemory(dev, &mi, NULL, &im));
	CK(vkBindImageMemory(dev, img, im, 0));
	VkImageViewCreateInfo vc = { VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO, .image = img, .viewType = VK_IMAGE_VIEW_TYPE_2D, .format = ic.format,
		.subresourceRange = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1 } };
	VkImageView iv;
	CK(vkCreateImageView(dev, &vc, NULL, &iv));
	VkAttachmentDescription ad = { .format = ic.format, .samples = VK_SAMPLE_COUNT_1_BIT, .loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR, .storeOp = VK_ATTACHMENT_STORE_OP_STORE,
		.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE, .stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE,
		.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED, .finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL };
	VkAttachmentReference ar = { 0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL };
	VkSubpassDescription sd = { .pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS, .colorAttachmentCount = 1, .pColorAttachments = &ar };
	VkSubpassDependency dep = { 0, VK_SUBPASS_EXTERNAL, VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
		VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, VK_ACCESS_TRANSFER_READ_BIT, 0 };
	VkRenderPassCreateInfo rc = { VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO, .attachmentCount = 1, .pAttachments = &ad, .subpassCount = 1, .pSubpasses = &sd,
		.dependencyCount = 1, .pDependencies = &dep };
	VkRenderPass rp;
	CK(vkCreateRenderPass(dev, &rc, NULL, &rp));
	VkFramebufferCreateInfo fc = { VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO, .renderPass = rp, .attachmentCount = 1, .pAttachments = &iv, .width = W, .height = H, .layers = 1 };
	VkFramebuffer fb;
	CK(vkCreateFramebuffer(dev, &fc, NULL, &fb));
	VkPushConstantRange pr = { VK_SHADER_STAGE_VERTEX_BIT, 0, 4 };
	VkPipelineLayoutCreateInfo plc = { VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO, .pushConstantRangeCount = 1, .pPushConstantRanges = &pr };
	VkPipelineLayout pl;
	CK(vkCreatePipelineLayout(dev, &plc, NULL, &pl));
	VkPipelineShaderStageCreateInfo st[2] = {
		{ VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_VERTEX_BIT, .module = shader(vert_spv, sizeof vert_spv), .pName = "main" },
		{ VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO, .stage = VK_SHADER_STAGE_FRAGMENT_BIT, .module = shader(frag_spv, sizeof frag_spv), .pName = "main" },
	};
	VkPipelineVertexInputStateCreateInfo vi = { VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO };
	VkPipelineInputAssemblyStateCreateInfo ia = { VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO, .topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST };
	VkViewport vp = { 0, 0, W, H, 0, 1 };
	VkRect2D sc = { { 0, 0 }, { W, H } };
	VkPipelineViewportStateCreateInfo vs = { VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO, .viewportCount = 1, .pViewports = &vp, .scissorCount = 1, .pScissors = &sc };
	VkPipelineRasterizationStateCreateInfo rs = { VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO, .polygonMode = VK_POLYGON_MODE_FILL, .cullMode = VK_CULL_MODE_NONE, .lineWidth = 1 };
	VkPipelineMultisampleStateCreateInfo ms = { VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO, .rasterizationSamples = VK_SAMPLE_COUNT_1_BIT };
	VkPipelineColorBlendAttachmentState cba = { .colorWriteMask = 0xf };
	VkPipelineColorBlendStateCreateInfo cbs = { VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO, .attachmentCount = 1, .pAttachments = &cba };
	VkGraphicsPipelineCreateInfo gc = { VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO, .stageCount = 2, .pStages = st, .pVertexInputState = &vi, .pInputAssemblyState = &ia,
		.pViewportState = &vs, .pRasterizationState = &rs, .pMultisampleState = &ms, .pColorBlendState = &cbs, .layout = pl, .renderPass = rp };
	VkPipeline gp;
	CK(vkCreateGraphicsPipelines(dev, VK_NULL_HANDLE, 1, &gc, NULL, &gp));
	Buf rb = mkbuf(W * H * 4ull, VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, VK_MEMORY_PROPERTY_HOST_CACHED_BIT);

	// Frame 1: background and the fixed RGB triangle only, for exact spot checks. Frame 2: plus 64 random triangles,
	// for the checksum and the picture (same driver must give the same bytes; other drivers differ only on edges).
	VkClearValue cv = { .color = { { 0.1f, 0.1f, 0.15f, 1 } } };
	VkRenderPassBeginInfo rbi = { VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO, .renderPass = rp, .framebuffer = fb, .renderArea = sc, .clearValueCount = 1, .pClearValues = &cv };
	uint32_t frame = 0;
	VkBufferImageCopy bic = { .imageSubresource = { VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1 }, .imageExtent = { W, H, 1 } };
	const uint8_t *px = rb.p;
	int ok = 1;
	uint64_t h = 0;
	for (int pass = 0; pass < 2; pass++) {
		VkCommandBuffer cb = cmdbegin();
		vkCmdBeginRenderPass(cb, &rbi, VK_SUBPASS_CONTENTS_INLINE);
		vkCmdBindPipeline(cb, VK_PIPELINE_BIND_POINT_GRAPHICS, gp);
		vkCmdPushConstants(cb, pl, VK_SHADER_STAGE_VERTEX_BIT, 0, 4, &frame);
		vkCmdDraw(cb, 3, pass ? 65 : 1, 0, 0);
		vkCmdEndRenderPass(cb);
		vkCmdCopyImageToBuffer(cb, img, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, rb.b, 1, &bic);
		CK(vkEndCommandBuffer(cb));
		submitwait(cb);
		if (pass == 0) {
			// corner: clear colour (26,26,38); centroid of the triangle (y = 0.8 - 1.6/3 in NDC): about 1/3 of each of R, G, B.
			const uint8_t *c0 = px, *c1 = px + ((size_t)(H * (1 + (0.8 - 1.6 / 3)) / 2) * W + W / 2) * 4;
			int bg = abs(c0[0] - 26) <= 1 && abs(c0[1] - 26) <= 1 && abs(c0[2] - 38) <= 1 && c0[3] == 255;
			int mid = abs(c1[0] - 85) <= 3 && abs(c1[1] - 85) <= 3 && abs(c1[2] - 85) <= 3;
			ok = bg && mid;
			printf("render: spot checks corner=(%u,%u,%u,%u) centroid=(%u,%u,%u) %s\n", c0[0], c0[1], c0[2], c0[3], c1[0], c1[1], c1[2], ok ? "PASS" : "FAIL");
		} else {
			h = fnv(px, W * H * 4ull);
			printf("render: %ux%u 65 triangles checksum fnv64=%016llx\n", W, H, (unsigned long long)h);
		}
	}
	if (out) {
		FILE *f = fopen(out, "wb");
		if (f) {
			fprintf(f, "P6\n%u %u\n255\n", W, H);
			for (uint32_t i = 0; i < W * H; i++) fwrite(px + i * 4, 1, 3, f);
			fclose(f);
			printf("render: wrote %s\n", out);
		}
	}

	// Frame rate: 2000 overlapping triangles per frame, 200 frames, one fence wait per 10 and then per 100 frames
	// (the difference shows the per-submit round trip, which is what Venus adds).
	enum { MAXPER = 100 };
	const uint32_t frames = 200;
	VkCommandBuffer cbs_[MAXPER];
	VkCommandBufferAllocateInfo cai = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO, .commandPool = pool, .level = VK_COMMAND_BUFFER_LEVEL_PRIMARY, .commandBufferCount = MAXPER };
	CK(vkAllocateCommandBuffers(dev, &cai, cbs_));
	for (uint32_t i = 0; i < MAXPER; i++) {
		VkCommandBufferBeginInfo bb = { VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO };
		CK(vkBeginCommandBuffer(cbs_[i], &bb));
		vkCmdBeginRenderPass(cbs_[i], &rbi, VK_SUBPASS_CONTENTS_INLINE);
		vkCmdBindPipeline(cbs_[i], VK_PIPELINE_BIND_POINT_GRAPHICS, gp);
		uint32_t fr = i + 1;
		vkCmdPushConstants(cbs_[i], pl, VK_SHADER_STAGE_VERTEX_BIT, 0, 4, &fr);
		vkCmdDraw(cbs_[i], 3, tris, 0, 0);
		vkCmdEndRenderPass(cbs_[i]);
		CK(vkEndCommandBuffer(cbs_[i]));
	}
	VkFence f;
	VkFenceCreateInfo fci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO };
	CK(vkCreateFence(dev, &fci, NULL, &f));
	// Untimed warm-up pass first, so the first timed run does not pay for first use.
	uint32_t pers[3] = { 100, 10, 100 };
	for (int k = 0; k < 3; k++) {
		uint32_t per = pers[k];
		double t0 = now();
		for (uint32_t done = 0; done < frames; done += per) {
			VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = per, .pCommandBuffers = cbs_ };
			CK(vkQueueSubmit(q, 1, &si, f));
			CK(vkWaitForFences(dev, 1, &f, VK_TRUE, UINT64_MAX));
			CK(vkResetFences(dev, 1, &f));
		}
		double t1 = now();
		if (k) printf("render: %u frames of %u triangles at %ux%u, %u frames per submit: %.1f fps\n", frames, tris, W, H, per, frames / (t1 - t0));
	}
	// A game-style loop: one submit per frame, up to 3 frames in flight (wait for the fence of frame N-3).
	{
		// VKTEST_EXPORT_FENCE=1: sync-fd exportable fences signalled by a separate empty submit, the way
		// virglrenderer's render server makes the fences it reports to the guest (vkr_queue_sync_submit).
		// (=2: the separate empty submit, but a plain fence, to tell the two apart)
		const char *xe = getenv("VKTEST_EXPORT_FENCE");
		const int exp = xe ? atoi(xe) : 0;
		VkExportFenceCreateInfo efi = { VK_STRUCTURE_TYPE_EXPORT_FENCE_CREATE_INFO, .handleTypes = VK_EXTERNAL_FENCE_HANDLE_TYPE_SYNC_FD_BIT };
		VkFenceCreateInfo xfci = { VK_STRUCTURE_TYPE_FENCE_CREATE_INFO, .pNext = exp == 1 ? &efi : NULL };
		VkFence fl[3];
		for (int i = 0; i < 3; i++) CK(vkCreateFence(dev, &xfci, NULL, &fl[i]));
		const uint32_t n = 600;
		// VKTEST_WAIT_NS: a finite fence-wait timeout, as virglrenderer's queue thread uses (3 s), to compare with UINT64_MAX.
		const char *we = getenv("VKTEST_WAIT_NS");
		const uint64_t wait_ns = we ? strtoull(we, NULL, 0) : UINT64_MAX;
		double t0 = now(), tw = 0, ts = 0;
		for (uint32_t i = 0; i < n; i++) {
			VkFence cur = fl[i % 3];
			double a = now();
			if (i >= 3) { CK(vkWaitForFences(dev, 1, &cur, VK_TRUE, wait_ns)); CK(vkResetFences(dev, 1, &cur)); }
			double b = now();
			VkSubmitInfo si = { VK_STRUCTURE_TYPE_SUBMIT_INFO, .commandBufferCount = 1, .pCommandBuffers = &cbs_[i % MAXPER] };
			if (exp) { CK(vkQueueSubmit(q, 1, &si, VK_NULL_HANDLE)); CK(vkQueueSubmit(q, 0, NULL, cur)); }
			else CK(vkQueueSubmit(q, 1, &si, cur));
			tw += b - a; ts += now() - b;
		}
		CK(vkWaitForFences(dev, 3, fl, VK_TRUE, UINT64_MAX));
		printf("render: %u frames of %u triangles, one submit per frame, 3 in flight%s: %.1f fps (per frame: %.3f ms waiting, %.3f ms in vkQueueSubmit)\n",
		       n, tris, exp == 1 ? " (exportable fence, separate empty submit)" : exp == 2 ? " (plain fence, separate empty submit)" : "", n / (now() - t0), tw * 1e3 / n, ts * 1e3 / n);
		for (int i = 0; i < 3; i++) vkDestroyFence(dev, fl[i], NULL);
	}
	// Round trip: an empty submit and a fence wait.
	double t0 = now();
	for (int i = 0; i < 100; i++) {
		CK(vkQueueSubmit(q, 0, NULL, f));
		CK(vkWaitForFences(dev, 1, &f, VK_TRUE, UINT64_MAX));
		CK(vkResetFences(dev, 1, &f));
	}
	printf("latency: empty submit + fence wait: %.3f ms\n", (now() - t0) * 10);
	vkDestroyFence(dev, f, NULL);
	freebuf(&rb);
	return ok ? 0 : 1;
}

static int cmd_xfer(void) {
	const VkDeviceSize sz = 256ull << 20;
	Buf hb = mkbuf(sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, VK_MEMORY_PROPERTY_HOST_CACHED_BIT);
	Buf db = mkbuf(sz, VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, 0);
	double t0 = now();
	memset(hb.p, 0x11, sz);
	double t1 = now();
	printf("xfer: CPU write to mapped memory, first touch: %.2f GB/s\n", sz / (t1 - t0) / 1e9);
	t0 = now();
	memset(hb.p, 0x5a, sz);
	t1 = now();
	printf("xfer: CPU write to mapped memory, again: %.2f GB/s\n", sz / (t1 - t0) / 1e9);
	VkCommandBuffer cb = cmdbegin();
	VkBufferCopy bc = { 0, 0, sz };
	vkCmdCopyBuffer(cb, hb.b, db.b, 1, &bc);
	CK(vkEndCommandBuffer(cb));
	t0 = now();
	submitwait(cb);
	t1 = now();
	printf("xfer: GPU copy host->device: %.2f GB/s\n", sz / (t1 - t0) / 1e9);
	memset(hb.p, 0, sz);
	cb = cmdbegin();
	vkCmdCopyBuffer(cb, db.b, hb.b, 1, &bc);
	CK(vkEndCommandBuffer(cb));
	t0 = now();
	submitwait(cb);
	t1 = now();
	printf("xfer: GPU copy device->host: %.2f GB/s\n", sz / (t1 - t0) / 1e9);
	t0 = now();
	uint64_t s = 0;
	const uint64_t *p = hb.p;
	for (size_t i = 0; i < sz / 8; i++) s += p[i];
	t1 = now();
	int ok = s == (sz / 8) * 0x5a5a5a5a5a5a5a5aull;
	printf("xfer: CPU read of mapped memory: %.2f GB/s, data %s\n", sz / (t1 - t0) / 1e9, ok ? "PASS" : "FAIL");
	freebuf(&hb);
	freebuf(&db);
	return ok ? 0 : 1;
}

int main(int argc, char **argv) {
	if (argc < 2) { fprintf(stderr, "usage: vktest info|compute|render [out.ppm]|xfer\n"); return 2; }
	init();
	int rc;
	if (!strcmp(argv[1], "info")) rc = cmd_info();
	else if (!strcmp(argv[1], "compute")) rc = cmd_compute();
	else if (!strcmp(argv[1], "render")) rc = cmd_render(argc > 2 ? argv[2] : NULL);
	else if (!strcmp(argv[1], "xfer")) rc = cmd_xfer();
	else { fprintf(stderr, "unknown command\n"); return 2; }
	vkDeviceWaitIdle(dev);
	vkDestroyCommandPool(dev, pool, NULL);
	vkDestroyDevice(dev, NULL);
	vkDestroyInstance(inst, NULL);
	return rc;
}
