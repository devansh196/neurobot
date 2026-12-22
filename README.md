# NeuroBot: EEG decoding of Hindi imagined speech

Group 18, Design Practicum (IC 201P), IIT Mandi.

A proof of concept with two parts: decoding imagined Hindi words from EEG, and a robotic arm simulation. The two are not yet connected: the arm is driven by typed English/Hinglish commands.

## EEG pipeline (`ml-pipeline/`)
- 64-channel ANT Neuro headset
- MNE preprocessing: filtering, epoching, baseline correction, pseudo-trial averaging
- Time-resolved decoding with logistic regression
  - 4-class direction commands: 50.3% peak accuracy (chance 25%)
  - Binary word property: 87.5% peak accuracy (chance 50%)
- A 3D-CNN + LSTM model was also explored

Peak figures are the best time point, not an average over the trial.

Main notebook: `EEG_DataAnalysis+ML_Model.ipynb`

## Robotic arm (`robotic-arm-simulation/`)
Flask app, spaCy command parsing and a PyBullet arm with inverse kinematics.

    pip install -r requirements.txt
    python app.py

## Dataset
[Google Drive](https://drive.google.com/drive/folders/1scRpbIvDKUIgq61dU386H4zd_zc1WAH1?usp=sharing)
