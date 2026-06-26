#!/bin/bash
avr-gcc -mmcu=attiny85 -Os -DF_CPU=1000000UL -c main.c -o main.o
avr-gcc -mmcu=attiny85 main.o -o main.elf
avr-objcopy -O ihex -R .eeprom main.elf main.hex
