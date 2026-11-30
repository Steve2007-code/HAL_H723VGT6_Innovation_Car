                /* 步长代价 = 基础 10 + 贴墙余量罚 + 参考线偏离罚 */
                {
                    uint16_t step = 10;
                    uint8_t  d    = Map_Dist(nr, nc);

                    step = (uint16_t)(step + (uint16_t)(ASTAR_WALL_W *
                           ((d >= ASTAR_WALL_MARGIN) ? 0 : (ASTAR_WALL_MARGIN - d))));
                    step = (uint16_t)(step + s_guide_cost(nr, nc));
                    ng = (uint16_t)(s_g[cur] + step);
