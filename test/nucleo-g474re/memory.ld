/* Specify the memory areas */
MEMORY
{
  FLASH (rx)     : ORIGIN = 0x08000000, LENGTH = 512K
  RAM (xrw)      : ORIGIN = 0x20000000, LENGTH = 128K
  CCMRAM (xrw)   : ORIGIN = 0x10000000, LENGTH = 0K
}

/* Generate a link error if heap and stack don't fit into RAM */
_Min_Heap_Size = 0x400;  /* required amount of heap  */
_Min_Stack_Size = 0x400; /* required amount of stack */
