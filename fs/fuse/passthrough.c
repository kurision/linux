// SPDX-License-Identifier: GPL-2.0
/*
 * FUSE passthrough to backing file.
 *
 * Copyright (c) 2023 CTERA Networks.
 */

#include "fuse_i.h"

#include <linux/file.h>
#include <linux/pagemap.h>
#include <linux/backing-file.h>
#include <linux/splice.h>

static inline struct file *fuse_file_passthrough(struct fuse_file *ff)
{
	return ff->passthrough;
}
static void fuse_file_accessed(struct file *file)
{
	struct inode *inode = file_inode(file);

	fuse_invalidate_atime(inode);
}

/*
 * Leave write errors for fsync() and close() of the file which wrote the data.
 * They also include failed time updates, for example of an unlinked file.
 */
static int fuse_passthrough_write_and_wait(struct address_space *mapping)
{
	int err = filemap_fdatawrite(mapping);

	filemap_fdatawait_keep_errors(mapping);

	return err;
}

/*
 * Write back what other files of this inode left in the page cache, because
 * passthrough io does not see it.
 */
static int fuse_passthrough_flush_cache(struct inode *inode, bool nowait)
{
	struct address_space *mapping = inode->i_mapping;

	if (!fuse_passthrough_mixed_io(get_fuse_conn(inode)) || !mapping->nrpages)
		return 0;

	if (nowait)
		return filemap_range_needs_writeback(mapping, 0, LLONG_MAX) ?
			-EAGAIN : 0;

	return fuse_passthrough_write_and_wait(mapping);
}

/*
 * Empty the page cache range before a write. invalidate_lock can not be held
 * during the write, because its source may be a mapping of the same file.
 */
static int fuse_passthrough_write_begin(struct inode *inode, loff_t pos,
					size_t len, unsigned int ki_flags)
{
	struct address_space *mapping = inode->i_mapping;
	int err;

	if (!fuse_passthrough_mixed_io(get_fuse_conn(inode)) || !mapping->nrpages)
		return 0;

	if (ki_flags & IOCB_NOWAIT)
		return -EAGAIN;

	err = fuse_passthrough_write_and_wait(mapping);
	if (err)
		return err;

	/* The position of an appending write is not known yet */
	if (ki_flags & IOCB_APPEND)
		return invalidate_inode_pages2(mapping);

	return invalidate_inode_pages2_range(mapping, pos >> PAGE_SHIFT,
					     (pos + len - 1) >> PAGE_SHIFT);
}

static void fuse_passthrough_end_write(struct kiocb *iocb, ssize_t ret)
{
	struct fuse_file *ff = iocb->ki_filp->private_data;
	struct inode *backing_inode = file_inode(fuse_file_passthrough(ff));
	struct inode *inode = file_inode(iocb->ki_filp);
	struct fuse_conn *fc = get_fuse_conn(inode);
	struct fuse_inode *fi = get_fuse_inode(inode);
	loff_t pos;

	spin_lock(&fi->lock);
	fi->attr_version = atomic64_inc_return(&fc->attr_version);
	/*
	 * This can run after a later truncate if the write was asynchronous, so
	 * do not extend the inode past the end of the backing file.
	 */
	pos = min(iocb->ki_pos, i_size_read(backing_inode));
	if (ret > 0 && pos > inode->i_size)
		i_size_write(inode, pos);
	/* The server's times are ignored, see fuse_get_cache_mask() */
	if (fc->writeback_cache) {
		inode_set_mtime_to_ts(inode, inode_get_mtime(backing_inode));
		inode_set_ctime_to_ts(inode, inode_get_ctime(backing_inode));
	}
	spin_unlock(&fi->lock);

	fuse_invalidate_attr_mask(inode, FUSE_STATX_MODSIZE);

	if (ret > 0 && fuse_passthrough_mixed_io(fc))
		invalidate_inode_pages2_range(inode->i_mapping,
					      (iocb->ki_pos - ret) >> PAGE_SHIFT,
					      (iocb->ki_pos - 1) >> PAGE_SHIFT);
}

ssize_t fuse_passthrough_read_iter(struct kiocb *iocb, struct iov_iter *iter)
{
	struct file *file = iocb->ki_filp;
	struct fuse_file *ff = file->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	size_t count = iov_iter_count(iter);
	struct backing_file_ctx ctx = {
		.cred = ff->cred,
		.accessed = fuse_file_accessed,
	};
	int err;

	pr_debug("%s: backing_file=0x%p, pos=%lld, len=%zu\n", __func__,
		 backing_file, iocb->ki_pos, count);

	if (!count)
		return 0;

	if (!backing_file)
		return fuse_ext_map_read_iter(iocb, iter);

	err = fuse_passthrough_flush_cache(file_inode(file),
					   iocb->ki_flags & IOCB_NOWAIT);
	if (err)
		return err;

	return backing_file_read_iter(backing_file, iter, iocb, iocb->ki_flags, &ctx);
}

ssize_t fuse_passthrough_write_iter(struct kiocb *iocb,
				    struct iov_iter *iter)
{
	struct file *file = iocb->ki_filp;
	struct inode *inode = file_inode(file);
	struct fuse_file *ff = file->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	size_t count = iov_iter_count(iter);
	ssize_t ret;
	struct backing_file_ctx ctx = {
		.cred = ff->cred,
		.end_write = fuse_passthrough_end_write,
	};

	pr_debug("%s: backing_file=0x%p, pos=%lld, len=%zu\n", __func__,
		 backing_file, iocb->ki_pos, count);

	if (!count)
		return 0;

	guard(rwsem_write)(&inode->i_rwsem);

	if (!backing_file)
		return fuse_ext_map_write_iter(iocb, iter);

	ret = fuse_passthrough_write_begin(inode, iocb->ki_pos, count, iocb->ki_flags);
	if (ret)
		return ret;

	ret = backing_file_write_iter(backing_file, iter, iocb, iocb->ki_flags,
				      &ctx);

	return ret;
}

ssize_t fuse_passthrough_splice_read(struct file *in, loff_t *ppos,
				     struct pipe_inode_info *pipe,
				     size_t len, unsigned int flags)
{
	struct fuse_file *ff = in->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	struct backing_file_ctx ctx = {
		.cred = ff->cred,
		.accessed = fuse_file_accessed,
	};
	struct kiocb iocb;
	ssize_t ret;

	pr_debug("%s: backing_file=0x%p, pos=%lld, len=%zu, flags=0x%x\n", __func__,
		 backing_file, *ppos, len, flags);

	if (!backing_file)
		return copy_splice_read(in, ppos, pipe, len, flags);

	ret = fuse_passthrough_flush_cache(file_inode(in), false);
	if (ret)
		return ret;

	init_sync_kiocb(&iocb, in);
	iocb.ki_pos = *ppos;
	ret = backing_file_splice_read(backing_file, &iocb, pipe, len, flags, &ctx);
	*ppos = iocb.ki_pos;

	return ret;
}

ssize_t fuse_passthrough_splice_write(struct pipe_inode_info *pipe,
				      struct file *out, loff_t *ppos,
				      size_t len, unsigned int flags)
{
	struct fuse_file *ff = out->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	struct inode *inode = file_inode(out);
	ssize_t ret;
	struct backing_file_ctx ctx = {
		.cred = ff->cred,
		.end_write = fuse_passthrough_end_write,
	};
	struct kiocb iocb;

	pr_debug("%s: backing_file=0x%p, pos=%lld, len=%zu, flags=0x%x\n", __func__,
		 backing_file, *ppos, len, flags);

	if (!backing_file)
		return iter_file_splice_write(pipe, out, ppos, len, flags);

	inode_lock(inode);
	init_sync_kiocb(&iocb, out);
	ret = fuse_passthrough_write_begin(inode, *ppos, len, iocb.ki_flags);
	if (ret)
		goto out_unlock;

	iocb.ki_pos = *ppos;
	ret = backing_file_splice_write(pipe, backing_file, &iocb, len, flags, &ctx);
	*ppos = iocb.ki_pos;
out_unlock:
	inode_unlock(inode);

	return ret;
}

ssize_t fuse_passthrough_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct fuse_file *ff = file->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	struct backing_file_ctx ctx = {
		.cred = ff->cred,
		.accessed = fuse_file_accessed,
	};
	int err;

	pr_debug("%s: backing_file=0x%p, start=%lu, end=%lu\n", __func__,
		 backing_file, vma->vm_start, vma->vm_end);

	if (!backing_file)
		return fuse_ext_map_mmap(file, vma);

	err = fuse_passthrough_flush_cache(file_inode(file), false);
	if (err)
		return err;

	return backing_file_mmap(backing_file, vma, &ctx);
}

int fuse_passthrough_fadvise(struct file *file, loff_t offset, loff_t len, int advice)
{
	struct fuse_file *ff = file->private_data;
	struct file *backing_file = fuse_file_passthrough(ff);
	const struct cred *old_cred;
	int ret;

	if (!backing_file)
		return generic_fadvise(file, offset, len, advice);

	old_cred = override_creds(ff->cred);
	ret = vfs_fadvise(backing_file, offset, len, advice);
	revert_creds(old_cred);

	return ret;
}

/*
 * Setup passthrough to a backing file.
 */
int fuse_passthrough_open(struct file *file, struct fuse_backing *fb)
{
	struct fuse_file *ff = file->private_data;
	struct file *backing_file;

	if (fb->type == FUSE_BACKING_EXTMAP) {
		if (fuse_backing_is_dax(fb) != !!IS_DAX(file_inode(file)))
			return fuse_EIO("dax mode mismatch");
		return 0;
	}

	if (fb->type != FUSE_BACKING_PATH)
		return fuse_EIO("invalid backing type");

	if (IS_DAX(file_inode(file)))
		return fuse_EIO("dax mode on backing file not supported");

	/* Allocate backing file per fuse file to store fuse path */
	backing_file = backing_file_open(file, file->f_flags, &fb->path, fb->cred);
	if (IS_ERR(backing_file))
		return fuse_EIO("failed to open backing file (%ld)", PTR_ERR(backing_file));

	ff->passthrough = backing_file;
	ff->cred = get_cred(fb->cred);

	pr_debug("%s: backing_id=%llu, fb=0x%p, backing_file=0x%p\n", __func__,
		 fb->backing_id, fb, ff->passthrough);

	return 0;
}

void fuse_passthrough_release(struct fuse_file *ff, struct fuse_backing *fb)
{
	struct file *backing_file = fuse_file_passthrough(ff);

	pr_debug("%s: fb=0x%p, backing_file=0x%p\n", __func__,
		 fb, backing_file);

	if (!backing_file)
		return;

	fput(backing_file);
	ff->passthrough = NULL;
	put_cred(ff->cred);
	ff->cred = NULL;
}
