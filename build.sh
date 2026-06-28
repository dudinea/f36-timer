#!/bin/bash
avr-gcc -mmcu=attiny85 -Os  -c main.c -o main.o
avr-gcc -mmcu=attiny85 main.o -o main.elf
avr-objcopy -O ihex -R .eeprom main.elf main.hex
