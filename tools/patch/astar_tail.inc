    /* 规划结果对参考线的最大偏离(mm), 供 Nav 打印"这条路贴不贴人画的线" */
    if (s_gn >= 2)
    {
        for (i = 0; i < n; i++)
        {
            float d = s_guide_distf(out[2 * i], out[2 * i + 1]) * MAP_CELL_MM;
            if (d > s_path_dev_mm) s_path_dev_mm = d;
        }
    }
    return n;
}
