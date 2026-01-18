#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim


# ========= 画像CNN =========
class ImageCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv2d(1, 16, 3, padding=1)
        self.conv2 = nn.Conv2d(16, 32, 3, padding=1)
        self.conv3 = nn.Conv2d(32, 64, 3, padding=1)
        self.pool = nn.MaxPool2d(2)
        self.fc = nn.Linear(64 * 4 * 4, 64)

    def forward(self, x):
        x = self.pool(torch.relu(self.conv1(x)))
        x = self.pool(torch.relu(self.conv2(x)))
        x = self.pool(torch.relu(self.conv3(x)))
        x = x.view(x.size(0), -1)
        x = torch.relu(self.fc(x))
        return x


# ========= 超音波 1D-CNN =========
class Sonar1DCNN(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv1d(1, 16, 3, padding=1)
        self.conv2 = nn.Conv1d(16, 32, 3, padding=1)
        self.global_pool = nn.AdaptiveAvgPool1d(1)

    def forward(self, x):
        x = x.unsqueeze(1)
        x = torch.relu(self.conv1(x))
        x = torch.relu(self.conv2(x))
        x = self.global_pool(x)
        return x.squeeze(-1)


# ========= IMU 1D-CNN + Attention =========
class IMU1DCNNWithAttention(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv1 = nn.Conv1d(1, 16, 5, padding=2)
        self.conv2 = nn.Conv1d(16, 32, 5, padding=2)
        self.att_fc = nn.Linear(32, 32)

    def forward(self, x):
        x = x.unsqueeze(1)
        x = torch.relu(self.conv1(x))
        x = torch.relu(self.conv2(x))
        mean_feat = x.mean(dim=2)
        att_weight = torch.sigmoid(self.att_fc(mean_feat))
        x = x * att_weight.unsqueeze(-1)
        x = x.mean(dim=2)
        return x


# ========= センサフュージョン + MLP =========
class SensorFusionBCPolicy(nn.Module):
    def __init__(self):
        super().__init__()
        self.img_cnn = ImageCNN()
        self.sonar_cnn = Sonar1DCNN()
        self.imu_cnn = IMU1DCNNWithAttention()

        self.sonar_gate = nn.Parameter(torch.tensor(1.0))
        self.imu_gate = nn.Parameter(torch.tensor(1.0))
        self.speed_gate = nn.Parameter(torch.tensor(1.0))

        # img(64) + sonar(32) + imu(32) + speed(1) = 129
        self.fc1 = nn.Linear(129, 128)
        self.fc2 = nn.Linear(128, 64)
        self.dropout = nn.Dropout(0.1)

        self.head_steer = nn.Linear(64, 1)
        self.head_throttle = nn.Linear(64, 1)

    def forward(self, img, sonar, imu, speed):
        img_feat = self.img_cnn(img)
        sonar_feat = self.sonar_cnn(sonar)
        imu_feat = self.imu_cnn(imu)

        sonar_feat = sonar_feat * self.sonar_gate
        imu_feat = imu_feat * self.imu_gate
        speed_feat = speed * self.speed_gate

        x = torch.cat([img_feat, sonar_feat, imu_feat, speed_feat], dim=1)

        x = torch.relu(self.fc1(x))
        x = self.dropout(x)
        x = torch.relu(self.fc2(x))
        x = self.dropout(x)

        steer = torch.tanh(self.head_steer(x).squeeze(-1))
        throttle = torch.sigmoid(self.head_throttle(x).squeeze(-1))

        return torch.stack([steer, throttle], dim=1)


# ========= BCトレーニング =========
def main():
    data = np.load("models/dataset.npz")

    img = torch.from_numpy(data["img"]).float()
    sonar = torch.from_numpy(data["sonar"]).float()
    imu = torch.from_numpy(data["imu"]).float()
    speed = torch.from_numpy(data["speed"]).float()
    act = torch.from_numpy(data["act"]).float()

    dataset = torch.utils.data.TensorDataset(img, sonar, imu, speed, act)
    loader = torch.utils.data.DataLoader(dataset, batch_size=64, shuffle=True)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    model = SensorFusionBCPolicy().to(device)

    optimizer = optim.Adam(model.parameters(), lr=1e-4)
    loss_fn = nn.SmoothL1Loss(beta=1.0)

    epochs = 50
    for epoch in range(epochs):
        model.train()
        total_loss = 0.0

        for batch_img, batch_sonar, batch_imu, batch_speed, batch_act in loader:
            batch_img = batch_img.to(device)
            batch_sonar = batch_sonar.to(device)
            batch_imu = batch_imu.to(device)
            batch_speed = batch_speed.to(device)
            batch_act = batch_act.to(device)

            pred = model(batch_img, batch_sonar, batch_imu, batch_speed)
            loss = loss_fn(pred, batch_act)

            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

            total_loss += loss.item() * batch_img.size(0)

        print(f"Epoch {epoch+1}/{epochs}, loss={total_loss/len(dataset):.6f}")

    os.makedirs("models", exist_ok=True)
    torch.save(model.state_dict(), "models/bc_sensor_fusion_policy.pth")
    print("Saved BC policy to models/bc_sensor_fusion_policy.pth")


if __name__ == "__main__":
    main()
