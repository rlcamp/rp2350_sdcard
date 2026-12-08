int spi_sd_read_blocks(void * buf, unsigned long blocks, unsigned long long block_address);
int spi_sd_write_blocks(const void * buf, const unsigned long blocks, const unsigned long long block_address);

int spi_sd_write_pre_erase(unsigned long blocks);
int spi_sd_init(unsigned baud_rate_reduction);
void spi_sd_shutdown(void);

int spi_sd_write_pre_erase(unsigned long blocks);
int spi_sd_write_blocks_start(unsigned long long block_address);
int spi_sd_write_some_blocks(const void * buf, const unsigned long blocks);
void spi_sd_write_blocks_end(void);

void spi_sd_restore_baud_rate(void);

unsigned long long get_card_sector_count(void);

/* provided by caller or modules other than the corresponding .c file due to fatfs shenanigans */
extern unsigned char verbose;
void yield(void); /* if not provided by caller, a weak symbol impl will be used */
extern unsigned char diskio_initted;
