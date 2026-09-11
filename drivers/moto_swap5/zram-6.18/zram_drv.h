/*
 * Compressed RAM block device
 *
 * Copyright (C) 2008, 2009, 2010  Nitin Gupta
 *               2012, 2013 Minchan Kim
 *
 * This code is released using a dual license strategy: BSD/GPL
 * You can choose the licence that better fits your requirements.
 *
 * Released under the terms of 3-clause BSD License
 * Released under the terms of GNU General Public License Version 2.0
 *
 */

#ifndef _ZRAM_DRV_H_
#define _ZRAM_DRV_H_

#ifdef CONFIG_ZRAM_EXT
/* Forward declaration for visibility in prototypes */
struct zram;
struct zram_pp_slot;
bool zram_can_store_page(struct zram *zram);
struct percpu_rw_semaphore;

void _trace_android_vh_pcpu_rwsem_lock_acquired(struct percpu_rw_semaphore *sem);
void _trace_android_vh_pcpu_rwsem_lock_released(struct percpu_rw_semaphore *sem);
#endif

#include <linux/rwsem.h>
#include <linux/zsmalloc.h>

#if IS_ENABLED(CONFIG_ZRAM_ANDROID_IOCTL)
#include <linux/xarray.h>
#endif

#include "zcomp.h"
#ifdef CONFIG_ZRAM_EXT
#include <linux/crypto.h>
#include <linux/device.h>
#include <linux/blkdev.h>
#include "zram_ext.h"
#include <linux/sched.h>
#include <linux/interrupt.h>
#include <linux/printk.h>
#endif

#define SECTORS_PER_PAGE_SHIFT	(PAGE_SHIFT - SECTOR_SHIFT)
#define SECTORS_PER_PAGE	(1 << SECTORS_PER_PAGE_SHIFT)

#define print_hex_dump_fmt(src, size) \
       print_hex_dump(KERN_ERR, "", DUMP_PREFIX_OFFSET, 16, 1, src, size, 1)
#define ZRAM_LOGICAL_BLOCK_SHIFT 12
#define ZRAM_LOGICAL_BLOCK_SIZE	(1 << ZRAM_LOGICAL_BLOCK_SHIFT)
#define ZRAM_SECTOR_PER_LOGICAL_BLOCK	\
	(1 << (ZRAM_LOGICAL_BLOCK_SHIFT - SECTOR_SHIFT))

/*
 * ZRAM is mainly used for memory efficiency so we want to keep memory
 * footprint small and thus squeeze size and zram pageflags into a flags
 * member. The lower ZRAM_FLAG_SHIFT bits is for object size (excluding
 * header), which cannot be larger than PAGE_SIZE (requiring PAGE_SHIFT
 * bits), the higher bits are for zram_pageflags.
 *
 * We use BUILD_BUG_ON() to make sure that zram pageflags don't overflow.
 */
#define ZRAM_FLAG_SHIFT (PAGE_SHIFT + 1)

/* Only 2 bits are allowed for comp priority index */
#define ZRAM_COMP_PRIORITY_MASK	0x3

/* Flags for zram pages (table[page_no].flags) */
enum zram_pageflags {
	ZRAM_SAME = ZRAM_FLAG_SHIFT,	/* Page consists the same element */
	ZRAM_ENTRY_LOCK, /* entry access lock bit */
	ZRAM_WB,	/* page is stored on backing_device */
#ifdef CONFIG_ZRAM_EXT
	ZRAM_UNDER_WB,  /* page is under writeback */
#endif
	ZRAM_PP_SLOT,	/* Selected for post-processing */
	ZRAM_HUGE,	/* Incompressible page */
	ZRAM_IDLE,	/* not accessed page since last idle marking */
	ZRAM_INCOMPRESSIBLE, /* none of the algorithms could compress it */

	ZRAM_COMP_PRIORITY_BIT1, /* First bit of comp priority index */
	ZRAM_COMP_PRIORITY_BIT2, /* Second bit of comp priority index */

	__NR_ZRAM_PAGEFLAGS,
};

/*
 * Allocated for each disk page.  We use bit-lock (ZRAM_ENTRY_LOCK bit
 * of flags) to save memory.  There can be plenty of entries and standard
 * locking primitives (e.g. mutex) will significantly increase sizeof()
 * of each entry and hence of the meta table.
 */
struct zram_table_entry {
	unsigned long handle;
#ifdef CONFIG_ZRAM_EXT
	unsigned long flags;
#ifdef CONFIG_ZRAM_TRACK_ENTRY_ACTIME
	ktime_t ac_time;
#endif
#else
	union {
		unsigned long __lock;
		struct attr {
			u32 flags;
#ifdef CONFIG_ZRAM_TRACK_ENTRY_ACTIME
			u32 ac_time;
#endif
		} attr;
	};
#endif
	struct lockdep_map dep_map;
#ifdef CONFIG_QPACE_INTEGRITY_DEBUG
	/*
	 * crc for page level verification
	 * only for compressed page(read_compressed_page)
	 */
	u32 crc;
#endif
};

#ifdef CONFIG_ZRAM_EXT
enum zram_error_types {
	ERR_TYPE1,
	ERR_TYPE2,
	NR_ERR_TYPES,
};
#endif

struct zram_stats {
	atomic64_t compr_data_size;	/* compressed size of pages stored */
	atomic64_t failed_reads;	/* can happen when memory is too low */
	atomic64_t failed_writes;	/* can happen when memory is too low */
	atomic64_t notify_free;	/* no. of swap slot free notifications */
	atomic64_t same_pages;		/* no. of same element filled pages */
	atomic64_t huge_pages;		/* no. of huge pages */
	atomic64_t huge_pages_since;	/* no. of huge pages since zram set up */
	atomic64_t pages_stored;	/* no. of pages currently stored */
	atomic_long_t max_used_pages;	/* no. of maximum pages stored */
	atomic64_t miss_free;		/* no. of missed free */
#ifdef CONFIG_ZRAM_EXT
	atomic64_t writestall;          /* no. of write slow paths */
#endif
#ifdef	CONFIG_ZRAM_WRITEBACK
	atomic64_t bd_count;		/* no. of pages in backing device */
	atomic64_t bd_reads;		/* no. of reads from backing device */
	atomic64_t bd_writes;		/* no. of writes from backing device */
#endif
#ifdef CONFIG_ZRAM_EXT
	atomic64_t bd_objcnt;
	atomic64_t bd_size;
	atomic64_t bd_max_count;
	atomic64_t bd_max_size;
	atomic64_t bd_objreads;
	atomic64_t bd_objwrites;
	atomic64_t error_count[NR_ERR_TYPES];
#endif
};

#if IS_ENABLED(CONFIG_QTI_PAGE_COMPRESSION_ENGINE)
#ifdef CONFIG_ZRAM_MULTI_COMP
#define ZRAM_PRIMARY_COMP	0U
#define ZRAM_FALLBACK_COMP	1U
#define ZRAM_SECONDARY_COMP	2U
#define ZRAM_MAX_COMPS	4U
#else
#define ZRAM_PRIMARY_COMP	0U
#define ZRAM_FALLBACK_COMP      1U
#define ZRAM_SECONDARY_COMP	1U
#define ZRAM_MAX_COMPS	2U
#endif
#else /* !CONFIG_QTI_PAGE_COMPRESSION_ENGINE */
#ifdef CONFIG_ZRAM_MULTI_COMP
#define ZRAM_PRIMARY_COMP	0U
#define ZRAM_SECONDARY_COMP	1U
#define ZRAM_MAX_COMPS	4U
#else
#define ZRAM_PRIMARY_COMP	0U
#define ZRAM_SECONDARY_COMP	0U
#define ZRAM_MAX_COMPS	1U
#endif
#endif /* CONFIG_QTI_PAGE_COMPRESSION_ENGINE */

struct zram {
	struct zram_table_entry *table;
	struct zs_pool *mem_pool;
	struct zcomp *comps[ZRAM_MAX_COMPS];
	struct zcomp_params params[ZRAM_MAX_COMPS];
	struct gendisk *disk;
	/* Prevent concurrent execution of device init */
	struct rw_semaphore init_lock;
	/*
	 * the number of pages zram can consume for storing compressed data
	 */
	unsigned long limit_pages;

	struct zram_stats stats;
	/*
	 * This is the limit on amount of *uncompressed* worth of data
	 * we can store in a disk.
	 */
	u64 disksize;	/* bytes */
	const char *comp_algs[ZRAM_MAX_COMPS];
	s8 num_active_comps;
	/*
	 * zram is claimed so open request will be failed
	 */
	bool claim; /* Protected by disk->open_mutex */
#if IS_ENABLED(CONFIG_QTI_PAGE_COMPRESSION_ENGINE)
	bool qpace; /* Indicate if zram device is using qpace HW engine */
#endif
#ifdef CONFIG_ZRAM_WRITEBACK
#ifdef CONFIG_ZRAM_EXT
	struct block_device *backing_dev;
	struct file *backing_dev_file;
	spinlock_t wb_limit_lock;
#else
	struct file *backing_dev;
#endif
	bool wb_limit_enable;
	bool compressed_wb;
	u32 wb_batch_size;
	u64 bd_wb_limit;
	struct block_device *bdev;
	unsigned long *bitmap;
	unsigned long nr_pages;
#endif
#if IS_ENABLED(CONFIG_ZRAM_ANDROID_IOCTL)
	struct xarray prefetch_cache;
#endif
#ifdef CONFIG_ZRAM_MEMORY_TRACKING
	struct dentry *debugfs_dir;
#endif
	atomic_t pp_in_progress;
#ifdef CONFIG_ZRAM_EXT
	struct mutex falloc_lock;
	spinlock_t bitmap_lock;
	spinlock_t prefetch_lock;
	spinlock_t read_work_lock;
	spinlock_t refcount_lock;
	struct task_struct *prefetchd;
	struct list_head prefetch_list;
	wait_queue_head_t prefetch_wait;
	unsigned long *falloc_bitmap;
	unsigned long *chunk_bitmap;
	struct zram_wb_work **read_work;
	unsigned long *read_bitmap;
	u16 *refcount_table;
	atomic_t nr_prefetch;
	unsigned char recompress_for_bit;
#endif
};

bool init_done(struct zram *zram);

#if defined CONFIG_ZRAM_WRITEBACK || defined CONFIG_ZRAM_MULTI_COMP

/*
 * A post-processing bucket is, essentially, a size class, this defines
 * the range (in bytes) of pp-slots sizes in particular bucket.
 */
#define PP_BUCKET_SIZE_RANGE	64
#define NUM_PP_BUCKETS		((PAGE_SIZE / PP_BUCKET_SIZE_RANGE) + 1)

struct zram_pp_ctl {
	struct list_head	pp_buckets[NUM_PP_BUCKETS];
	u64			processed_bytes;
};

struct zram_pp_ctl *init_pp_ctl(void);
void release_pp_ctl(struct zram *zram, struct zram_pp_ctl *ctl);
#endif

#ifdef CONFIG_ZRAM_WRITEBACK
struct zram_wb_ctl {
	/* idle list is accessed only by the writeback task, no concurency */
	struct list_head idle_reqs;
	/* done list is accessed concurrently, protect by done_lock */
	struct list_head done_reqs;
	wait_queue_head_t done_wait;
	spinlock_t done_lock;
	atomic_t num_inflight;
	u64 processed_bytes;
};

struct zram_wb_ctl *init_wb_ctl(struct zram *zram);
void release_wb_ctl(struct zram_wb_ctl *wb_ctl);
int scan_slots_for_writeback(struct zram *zram, u32 mode,
			     unsigned long lo, unsigned long hi,
			     struct zram_pp_ctl *ctl);
int zram_writeback_slots(struct zram *zram,
			 struct zram_pp_ctl *ctl,
			 struct zram_wb_ctl *wb_ctl);
int scan_slot_for_prefetch(struct zram *zram, unsigned long index,
			   struct zram_pp_ctl *ctl);
int zram_prefetch_slots(struct zram *zram, struct zram_pp_ctl *ctl);
#endif

#if IS_ENABLED(CONFIG_ZRAM_ANDROID_IOCTL)
void zram_prefetch_cache_init(struct zram *zram);
void zram_prefetch_cache_destroy(struct zram *zram);
bool zram_prefetch_cache_exist(struct zram *zram, u32 index);
int zram_prefetch_cache_store(struct zram *zram, u32 index,
			      unsigned long blk_idx);
int zram_prefetch_cache_reuse(struct zram *zram, u32 index);
int zram_prefetch_cache_drop(struct zram *zram, u32 index);
#else
static inline void zram_prefetch_cache_init(struct zram *zram) {};
static inline void zram_prefetch_cache_destroy(struct zram *zram) {};
static inline bool zram_prefetch_cache_exist(struct zram *zram, u32 index)
{
	return false;
}

static inline int zram_prefetch_cache_store(struct zram *zram, u32 index,
					    unsigned long blk_idx)
{
	return 0; /* unsupported */
}

static inline int zram_prefetch_cache_reuse(struct zram *zram, u32 index)
{
	return -EOPNOTSUPP;
}

static inline int zram_prefetch_cache_drop(struct zram *zram, u32 index)
{
	return -EOPNOTSUPP;
}
#endif

#ifdef CONFIG_ZRAM_EXT
unsigned long zram_get_handle(struct zram *zram, u32 index);
void zram_set_handle(struct zram *zram, u32 index, unsigned long handle);
bool zram_test_flag(struct zram *zram, u32 index, enum zram_pageflags flag);
void zram_set_flag(struct zram *zram, u32 index, enum zram_pageflags flag);
void zram_clear_flag(struct zram *zram, u32 index, enum zram_pageflags flag);
size_t zram_get_obj_size(struct zram *zram, u32 index);
void zram_set_obj_size(struct zram *zram, u32 index, size_t size);
bool zram_allocated(struct zram *zram, u32 index);
void zram_slot_lock(struct zram *zram, u32 index);
bool zram_slot_trylock(struct zram *zram, u32 index);
void zram_slot_unlock(struct zram *zram, u32 index);
void zram_free_page(struct zram *zram, size_t index);
void free_block_bdev(struct zram *zram, unsigned long blk_idx);
void free_block_bdev_ext(struct zram *zram, unsigned long handle);
u32 zram_get_priority(struct zram *zram, u32 index);
long get_zram_total_kbytes(struct zram *zram);
#endif

#ifdef CONFIG_ZRAM_EXT
void release_pp_slot(struct zram *zram, struct zram_pp_slot *pps);
int zram_read_from_zspool(struct zram *zram, struct page *page, u32 index);
void zcomp_stream_put(struct zcomp_strm *zstrm);
#endif

#endif
