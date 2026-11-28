"""
train_and_convert_tflite.py
----------------------------
STRETCH GOAL - Phase I Objective 2 (Edge Optimization)

What this file does, in plain terms:
Your main detector_v2.py uses simple math (EAR) - no trained AI model needed,
and it already runs fast. This script is for the OPTIONAL upgrade path
where instead of EAR math, you train a small neural network (CNN) to
classify a cropped eye image as "open" or "closed", then shrink
("quantize") that model with TensorFlow Lite so it could run efficiently
on small/embedded hardware.

This directly demonstrates the "edge-oriented inference" and "model
quantization" objectives from your Phase I document, with real before/after
model-size numbers you can quote in your report.

HOW TO GET DATA:
Download a public eye-state dataset such as:
  - "Closed Eyes In The Wild" (CEW) dataset, or
  - the eye crops from the NTHU-DDD / MRL Eye dataset
Organize it into two folders before running this script:
  dataset/open/   -> images of open eyes
  dataset/closed/ -> images of closed eyes

Then run:
  python train_and_convert_tflite.py
"""

import os
import numpy as np
import tensorflow as tf
from tensorflow.keras import layers, models

IMG_SIZE = 64
DATASET_DIR = "dataset"   # expects dataset/open/*.jpg and dataset/closed/*.jpg
MODEL_OUT = "eye_state_model.h5"
TFLITE_OUT = "eye_state_model.tflite"
TFLITE_QUANT_OUT = "eye_state_model_quant.tflite"


def build_model():
    """A tiny CNN - intentionally small so it is realistic for edge deployment."""
    model = models.Sequential([
        layers.Input(shape=(IMG_SIZE, IMG_SIZE, 1)),
        layers.Conv2D(8, 3, activation='relu'),
        layers.MaxPooling2D(),
        layers.Conv2D(16, 3, activation='relu'),
        layers.MaxPooling2D(),
        layers.Flatten(),
        layers.Dense(16, activation='relu'),
        layers.Dense(1, activation='sigmoid'),  # 0 = closed, 1 = open
    ])
    model.compile(optimizer='adam', loss='binary_crossentropy', metrics=['accuracy'])
    return model


def load_dataset():
    """Loads images using Keras' built-in directory loader.
    Expects: dataset/open/*.jpg  and  dataset/closed/*.jpg
    """
    train_ds = tf.keras.utils.image_dataset_from_directory(
        DATASET_DIR, validation_split=0.2, subset="training", seed=42,
        image_size=(IMG_SIZE, IMG_SIZE), color_mode="grayscale", batch_size=32,
    )
    val_ds = tf.keras.utils.image_dataset_from_directory(
        DATASET_DIR, validation_split=0.2, subset="validation", seed=42,
        image_size=(IMG_SIZE, IMG_SIZE), color_mode="grayscale", batch_size=32,
    )
    normalization = layers.Rescaling(1. / 255)
    train_ds = train_ds.map(lambda x, y: (normalization(x), y))
    val_ds = val_ds.map(lambda x, y: (normalization(x), y))
    return train_ds, val_ds


def main():
    if not os.path.isdir(DATASET_DIR):
        print(f"ERROR: '{DATASET_DIR}/' not found. Download a public eye-state "
              f"dataset first and arrange it as dataset/open/ and dataset/closed/.")
        return

    train_ds, val_ds = load_dataset()
    model = build_model()
    print(model.summary())

    history = model.fit(train_ds, validation_data=val_ds, epochs=10)
    model.save(MODEL_OUT)
    print(f"Saved trained model to {MODEL_OUT}")

    # ---- Convert to plain TFLite ----
    converter = tf.lite.TFLiteConverter.from_keras_model(model)
    tflite_model = converter.convert()
    with open(TFLITE_OUT, "wb") as f:
        f.write(tflite_model)

    # ---- Convert to QUANTIZED TFLite (smaller, faster, for edge devices) ----
    converter_quant = tf.lite.TFLiteConverter.from_keras_model(model)
    converter_quant.optimizations = [tf.lite.Optimize.DEFAULT]
    tflite_quant_model = converter_quant.convert()
    with open(TFLITE_QUANT_OUT, "wb") as f:
        f.write(tflite_quant_model)

    # ---- Report size comparison (quote these numbers in your Phase III report) ----
    h5_size = os.path.getsize(MODEL_OUT) / 1024
    tflite_size = os.path.getsize(TFLITE_OUT) / 1024
    quant_size = os.path.getsize(TFLITE_QUANT_OUT) / 1024
    print("\n--- Model size comparison (for your Performance Analysis section) ---")
    print(f"Original Keras model (.h5):      {h5_size:.1f} KB")
    print(f"TFLite model (.tflite):          {tflite_size:.1f} KB")
    print(f"Quantized TFLite model:          {quant_size:.1f} KB")
    print(f"Final validation accuracy:       {history.history['val_accuracy'][-1]*100:.1f}%")


if __name__ == "__main__":
    main()
