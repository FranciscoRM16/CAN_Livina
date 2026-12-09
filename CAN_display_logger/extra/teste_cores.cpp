uint16_t rgb(uint8_t r, uint8_t g, uint8_t b){
  return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3);
}

uint8_t r_cor(uint16_t cor){
  return (cor & 0b1111100000000000) >> 8;
}

uint8_t g_cor(uint16_t cor){
  return (cor & 0b0000011111100000) >> 3;
}

uint8_t b_cor(uint16_t cor){
  return (cor & 0b0000000000011111) << 3;
}