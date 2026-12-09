/* SPDX-License-Identifier: GPL-2.0-only */
/* Kernel-owned OUTPUT2 storage with one scatterlist per DMA-BUF mapping. */
struct sc_output2_export {
	struct device *dev;
	struct sg_table *sgt;
	void *cpu;
	size_t size;
};

static struct sg_table *sc_output2_export_map(struct dma_buf_attachment *attach,
					       enum dma_data_direction direction)
{
	struct sc_output2_export *output = attach->dmabuf->priv;
	struct scatterlist *from, *to;
	struct sg_table *table;
	unsigned int i;
	int ret;

	table = kzalloc_obj(*table);
	if (!table)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table(table, output->sgt->orig_nents, GFP_KERNEL);
	if (ret)
		goto free_table;

	to = table->sgl;
	for_each_sgtable_sg(output->sgt, from, i) {
		sg_set_page(to, sg_page(from), from->length, from->offset);
		to = sg_next(to);
	}
	ret = dma_map_sgtable(attach->dev, table, direction, 0);
	if (ret)
		goto free_sg;
	return table;

free_sg:
	sg_free_table(table);
free_table:
	kfree(table);
	return ERR_PTR(ret);
}

static void sc_output2_export_unmap(struct dma_buf_attachment *attach,
				     struct sg_table *table, enum dma_data_direction direction)
{
	dma_unmap_sgtable(attach->dev, table, direction, 0);
	sg_free_table(table);
	kfree(table);
}

static void sc_output2_export_release(struct dma_buf *dma)
{
	struct sc_output2_export *output = dma->priv;

	dma_vunmap_noncontiguous(output->dev, output->cpu);
	dma_free_noncontiguous(output->dev, output->size, output->sgt, DMA_FROM_DEVICE);
	put_device(output->dev);
	kfree(output);
}

/* CPU reads are bracketed by the owning V4L2 session's ACQUIRE/RETURN.
 * A mapping may outlive the session: the dma-buf holds the allocation. */
static int sc_output2_mmap(struct dma_buf *dma, struct vm_area_struct *vma)
{
	struct sc_output2_export *output = dma->priv;

	if (!(vma->vm_flags & VM_MAYSHARE) || (vma->vm_flags & (VM_WRITE | VM_EXEC)) ||
	    vma->vm_pgoff || vma->vm_end - vma->vm_start != output->size)
		return -EINVAL;
	vm_flags_clear(vma, VM_MAYWRITE | VM_MAYEXEC);
	return dma_mmap_noncontiguous(output->dev, vma, output->size, output->sgt);
}

static const struct dma_buf_ops sc_output2_export_ops = {
	.mmap = sc_output2_mmap,
	.map_dma_buf = sc_output2_export_map,
	.unmap_dma_buf = sc_output2_export_unmap,
	.release = sc_output2_export_release,
};

static int sc_export_output2_alloc(struct device *dev, struct sc_pool_buffer *buf)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct sc_output2_export *output;
	struct sg_table *table;
	struct dma_buf *dma;
	size_t size = PAGE_ALIGN(buf->size);
	dma_addr_t addr;
	int ret = -ENOMEM;

	output = kzalloc_obj(*output);
	if (!output)
		return -ENOMEM;
	table = dma_alloc_noncontiguous(dev, size, DMA_FROM_DEVICE, GFP_KERNEL, 0);
	if (!table)
		goto free_output;
	addr = sg_dma_address(table->sgl);
	if (table->nents != 1 || sg_dma_len(table->sgl) < size ||
	    addr < 0x25800000 || addr > 0xdf000000 - size) {
		ret = -ERANGE;
		goto free_table;
	}
	output->cpu = dma_vmap_noncontiguous(dev, size, table);
	if (!output->cpu)
		goto free_table;

	/* Every exported byte belongs to this session, including padding. */
	memset(output->cpu, 0, size);
	flush_kernel_vmap_range(output->cpu, size);
	dma_sync_sgtable_for_device(dev, table, DMA_FROM_DEVICE);

	output->dev = get_device(dev);
	output->size = size;
	output->sgt = table;
	info.exp_name = "sc8180x-output2";
	info.ops = &sc_output2_export_ops;
	info.size = size;
	info.flags = O_RDONLY;
	info.priv = output;
	dma = dma_buf_export(&info);
	if (IS_ERR(dma)) {
		ret = PTR_ERR(dma);
		goto free_map;
	}
	buf->output2_export = dma;
	buf->sgt = table;
	buf->cpu = output->cpu;
	buf->iova = addr;
	return 0;

free_map:
	put_device(output->dev);
	dma_vunmap_noncontiguous(dev, output->cpu);
free_table:
	dma_free_noncontiguous(dev, size, table, DMA_FROM_DEVICE);
free_output:
	kfree(output);
	return ret;
}
