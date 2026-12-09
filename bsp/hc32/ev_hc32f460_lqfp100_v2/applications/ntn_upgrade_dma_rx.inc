static rt_bool_t upgrade_uart_check_and_latch_err(const char *stage)
{
    en_flag_status_t ore = USART_GetStatus(CM_USART3, USART_FLAG_OVERRUN);
    en_flag_status_t fe = USART_GetStatus(CM_USART3, USART_FLAG_FRAME_ERR);
    en_flag_status_t pe = USART_GetStatus(CM_USART3, USART_FLAG_PARITY_ERR);

    if (ore == SET || fe == SET || pe == SET)
    {
        if (SET == USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL))
            (void)USART_ReadData(CM_USART3);
        USART_ClearStatus(CM_USART3, USART_FLAG_PARITY_ERR | USART_FLAG_FRAME_ERR | USART_FLAG_OVERRUN);
        _upgrade_rx_overrun = RT_TRUE;
        rt_kprintf("[ntn-upg] uart %s ore=%d fe=%d pe=%d baud=%lu tail=%u\n",
                   stage, ore == SET ? 1 : 0, fe == SET ? 1 : 0, pe == SET ? 1 : 0,
                   (unsigned long)_upgrade_baud, (unsigned int)_upgrade_dma_tail);
        return RT_TRUE;
    }
    return RT_FALSE;
}

rt_size_t ntn_upgrade_uart_read(void *data, rt_size_t len, rt_uint32_t timeout_ms)
{
    rt_size_t done = 0U;
    rt_tick_t start = rt_tick_get();
    rt_tick_t limit = rt_tick_from_millisecond(timeout_ms);

    if (len == 0U || _ntn_dev == RT_NULL || !_upgrade_uart || _upgrade_rx_overrun)
        return 0U;

    while (done < len)
    {
        rt_uint32_t rem;
        rt_uint16_t head;
        rt_bool_t tc;
        rt_tick_t now, elapsed;

        if (upgrade_uart_check_and_latch_err("rx"))
            return 0U;

        rem = DMA_GetTransCount(CM_DMA1, DMA_CH2);
        head = (rem > sizeof(_upgrade_buf))
                   ? 0U
                   : (rt_uint16_t)(sizeof(_upgrade_buf) - rem);
        tc = (DMA_GetTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2) == SET);
        now = rt_tick_get();

        if ((tc || rem == 0U) && USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL) == SET)
        {
            (void)USART_ReadData(CM_USART3);
            DMA_ClearTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2);
            _upgrade_rx_overrun = RT_TRUE;
            rt_kprintf("[ntn-upg] dma overflow baud=%lu head=%u tail=%u tc=%d\n",
                       (unsigned long)_upgrade_baud, (unsigned int)head,
                       (unsigned int)_upgrade_dma_tail, tc ? 1 : 0);
            return 0U;
        }
        if (_upgrade_rx_overrun)
            return 0U;

        if (head > _upgrade_dma_tail)
        {
            rt_size_t avail = (rt_size_t)(head - _upgrade_dma_tail);
            rt_size_t chunk = avail > (len - done) ? (len - done) : avail;

            memcpy((rt_uint8_t *)data + done, _upgrade_buf + _upgrade_dma_tail, chunk);
            _upgrade_dma_tail = (rt_uint16_t)(_upgrade_dma_tail + chunk);
            done += chunk;
        }

        if (_upgrade_dma_tail == head && head >= sizeof(_upgrade_buf) / 2U)
        {
            rt_uint32_t post_rem;

            DMA_ChCmd(CM_DMA1, DMA_CH2, DISABLE);
            if (upgrade_uart_check_and_latch_err("rearm"))
            {
                DMA_ChCmd(CM_DMA1, DMA_CH2, ENABLE);
                return 0U;
            }
            post_rem = DMA_GetTransCount(CM_DMA1, DMA_CH2);
            if (post_rem == rem && USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL) == RESET)
            {
                DMA_ClearTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2 | DMA_FLAG_BTC_CH2);
                (void)DMA_SetDestAddr(CM_DMA1, DMA_CH2, (uint32_t)_upgrade_buf);
                (void)DMA_SetTransCount(CM_DMA1, DMA_CH2, (uint16_t)sizeof(_upgrade_buf));
                _upgrade_dma_tail = 0U;
            }
            else if (post_rem == 0U && USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL) == SET)
            {
                (void)USART_ReadData(CM_USART3);
                DMA_ClearTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2);
                _upgrade_rx_overrun = RT_TRUE;
                DMA_ChCmd(CM_DMA1, DMA_CH2, ENABLE);
                return 0U;
            }
            DMA_ChCmd(CM_DMA1, DMA_CH2, ENABLE);
        }

        if (done >= len)
        {
            if (upgrade_uart_check_and_latch_err("post"))
                return 0U;
            if ((DMA_GetTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2) == SET ||
                 DMA_GetTransCount(CM_DMA1, DMA_CH2) == 0U) &&
                USART_GetStatus(CM_USART3, USART_FLAG_RX_FULL) == SET)
            {
                (void)USART_ReadData(CM_USART3);
                DMA_ClearTransCompleteStatus(CM_DMA1, DMA_FLAG_TC_CH2);
                _upgrade_rx_overrun = RT_TRUE;
                return 0U;
            }
            break;
        }

        elapsed = now - start;
        if (elapsed >= limit)
            break;
        rt_thread_mdelay(1U);
    }
    if (upgrade_uart_check_and_latch_err("end"))
        return 0U;
    return done;
}
