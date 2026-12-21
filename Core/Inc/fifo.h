#ifndef FIFO_H
#define FIFO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// Kapazität der Queue (kannst du hier beliebig anpassen)
#define FIFO_CAPACITY 12

// Datentyp der Messwerte (bei Bedarf z.B. auf float oder uint16_t ändern)
typedef double fifo_item_t;

typedef struct {
    fifo_item_t buffer[FIFO_CAPACITY];
    size_t head;  // Schreib-Index
    size_t count; // Anzahl aktuell gespeicherter Werte
} Fifo_t;

// Grundfunktionen
void Fifo_Init(Fifo_t *fifo);
void Fifo_Push(Fifo_t *fifo, fifo_item_t value);
bool Fifo_Pop(Fifo_t *fifo, fifo_item_t *out_value);

// Statusabfragen
bool Fifo_IsEmpty(const Fifo_t *fifo);
bool Fifo_IsFull(const Fifo_t *fifo);
size_t Fifo_Count(const Fifo_t *fifo);

// Hilfsfunktionen für Historie / Auswertung (ohne Werte zu löschen)
bool Fifo_GetAt(const Fifo_t *fifo, size_t index, fifo_item_t *out_value);
fifo_item_t Fifo_Average(const Fifo_t *fifo);

// Print
void Fifo_Print(const Fifo_t *fifo);


#ifdef __cplusplus
}
#endif

#endif // FIFO_H
