#include "fifo.h"
#include <string.h>
#include <stdio.h>

void Fifo_Init(Fifo_t *fifo) {
    if (fifo == NULL) return;
    memset(fifo->buffer, 0, sizeof(fifo->buffer));
    fifo->head = 0;
    fifo->count = 0;
}

void Fifo_Push(Fifo_t *fifo, fifo_item_t value) {
    if (fifo == NULL) return;

    fifo->buffer[fifo->head] = value;
    fifo->head = (fifo->head + 1) % FIFO_CAPACITY;

    if (fifo->count < FIFO_CAPACITY) {
        fifo->count++;
    }
}

bool Fifo_Pop(Fifo_t *fifo, fifo_item_t *out_value) {
    if (fifo == NULL || fifo->count == 0) {
        return false; // Queue ist leer
    }

    // Ältestes Element berechnen
    size_t tail = (fifo->head + FIFO_CAPACITY - fifo->count) % FIFO_CAPACITY;
    
    if (out_value != NULL) {
        *out_value = fifo->buffer[tail];
    }
    
    fifo->count--;
    return true;
}

bool Fifo_IsEmpty(const Fifo_t *fifo) {
    return (fifo == NULL || fifo->count == 0);
}

bool Fifo_IsFull(const Fifo_t *fifo) {
    return (fifo != NULL && fifo->count == FIFO_CAPACITY);
}

size_t Fifo_Count(const Fifo_t *fifo) {
    return (fifo != NULL) ? fifo->count : 0;
}

// Liest das Element an Position 'index' (0 = ältester Wert, count-1 = neuester Wert)
bool Fifo_GetAt(const Fifo_t *fifo, size_t index, fifo_item_t *out_value) {
    if (fifo == NULL || out_value == NULL || index >= fifo->count) {
        return false;
    }

    size_t tail = (fifo->head + FIFO_CAPACITY - fifo->count) % FIFO_CAPACITY;
    size_t target_idx = (tail + index) % FIFO_CAPACITY;
    
    *out_value = fifo->buffer[target_idx];
    return true;
}

// Berechnet den Durchschnitt aller aktuell gespeicherten Messwerte
fifo_item_t Fifo_Average(const Fifo_t *fifo) {
    if (fifo == NULL || fifo->count == 0) {
        return 0;
    }

    double sum = 0; // int64_t verhindert Überläufe beim Aufsummieren
    for (size_t i = 0; i < fifo->count; i++) {
        fifo_item_t val = 0;
        Fifo_GetAt(fifo, i, &val);
        sum += val;
    }

    return (fifo_item_t)(sum / (double)fifo->count);
}

void Fifo_Print(const Fifo_t *fifo) {
    if (fifo == NULL) return;

    printf("FIFO [%zu/%d]: [", fifo->count, FIFO_CAPACITY);

    for (size_t i = 0; i < fifo->count; i++) {
        fifo_item_t val = 0;
        Fifo_GetAt(fifo, i, &val);
        
        printf("%.2f", (double)val); // %ld passt für int32_t
        if (i < fifo->count - 1) {
            printf(", ");
        }
    }

    printf("]\r\n");
}
