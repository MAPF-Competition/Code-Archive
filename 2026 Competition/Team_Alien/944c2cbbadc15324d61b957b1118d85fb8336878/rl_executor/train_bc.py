"""
Behavioral Cloning: train the executor policy to mimic baseline MCP decisions.
This produces a policy that is at least as good as the baseline.
"""

import argparse
import torch
import torch.nn as nn
from torch.utils.data import DataLoader, random_split
from pathlib import Path

from model import ExecutorPolicy
from dataset import load_dataset


def train(args):
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")

    # Load dataset (auto-detect map dimensions from data)
    dataset = load_dataset(args.data_dir)

    # Split train/val
    val_size = int(len(dataset) * 0.1)
    train_size = len(dataset) - val_size
    train_dataset, val_dataset = random_split(dataset, [train_size, val_size])

    train_loader = DataLoader(train_dataset, batch_size=args.batch_size, shuffle=True, num_workers=4)
    val_loader = DataLoader(val_dataset, batch_size=args.batch_size, shuffle=False, num_workers=4)

    print(f"Train: {train_size}, Val: {val_size}")

    # Model
    model = ExecutorPolicy(hidden_dim=args.hidden_dim).to(device)
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr, weight_decay=1e-5)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=args.epochs)

    # Class weights for imbalanced GO/STOP
    all_actions = dataset.actions
    go_count = (all_actions == 1).sum().item()
    stop_count = (all_actions == 0).sum().item()
    total = go_count + stop_count
    weights = torch.tensor([total / (2 * stop_count), total / (2 * go_count)], dtype=torch.float32).to(device)
    criterion = nn.CrossEntropyLoss(weight=weights)

    best_val_acc = 0.0

    for epoch in range(args.epochs):
        # Train
        model.train()
        total_loss = 0.0
        correct = 0
        total = 0

        for features, actions in train_loader:
            features = features.to(device)
            actions = actions.to(device)

            logits, _ = model(features)
            loss = criterion(logits, actions)

            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

            total_loss += loss.item() * features.size(0)
            preds = logits.argmax(dim=-1)
            correct += (preds == actions).sum().item()
            total += features.size(0)

        train_loss = total_loss / total
        train_acc = correct / total

        # Validate
        model.eval()
        val_correct = 0
        val_total = 0
        val_go_correct = 0
        val_go_total = 0
        val_stop_correct = 0
        val_stop_total = 0

        with torch.no_grad():
            for features, actions in val_loader:
                features = features.to(device)
                actions = actions.to(device)

                logits, _ = model(features)
                preds = logits.argmax(dim=-1)

                val_correct += (preds == actions).sum().item()
                val_total += features.size(0)

                # Per-class accuracy
                go_mask = actions == 1
                stop_mask = actions == 0
                val_go_correct += (preds[go_mask] == 1).sum().item()
                val_go_total += go_mask.sum().item()
                val_stop_correct += (preds[stop_mask] == 0).sum().item()
                val_stop_total += stop_mask.sum().item()

        val_acc = val_correct / val_total
        val_go_acc = val_go_correct / val_go_total if val_go_total > 0 else 0
        val_stop_acc = val_stop_correct / val_stop_total if val_stop_total > 0 else 0

        scheduler.step()

        print(f"Epoch {epoch+1}/{args.epochs} | "
              f"Train Loss: {train_loss:.4f}, Acc: {train_acc:.4f} | "
              f"Val Acc: {val_acc:.4f} (GO: {val_go_acc:.4f}, STOP: {val_stop_acc:.4f})")

        # Save best model
        if val_acc > best_val_acc:
            best_val_acc = val_acc
            save_path = Path(args.output_dir) / "bc_policy.pt"
            save_path.parent.mkdir(parents=True, exist_ok=True)
            torch.save({
                "state_dict": model.state_dict(),
                "map_cols": dataset.map_cols,
                "map_rows": dataset.map_rows,
                "hidden_dim": args.hidden_dim,
                "val_acc": val_acc,
            }, save_path)

            # Also export TorchScript
            ts_path = Path(args.output_dir) / "bc_policy_scripted.pt"
            scripted = torch.jit.script(model.cpu())
            scripted.save(str(ts_path))
            model.to(device)
            print(f"  Saved best model (val_acc={val_acc:.4f}) -> {save_path}")

    print(f"\nBest validation accuracy: {best_val_acc:.4f}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Behavioral Cloning for Executor Policy")
    parser.add_argument("--data-dir", type=str, default="data", help="Directory with CSV log files")
    parser.add_argument("--output-dir", type=str, default="checkpoints", help="Directory for saved models")
    parser.add_argument("--batch-size", type=int, default=4096, help="Batch size")
    parser.add_argument("--epochs", type=int, default=50, help="Number of epochs")
    parser.add_argument("--lr", type=float, default=1e-3, help="Learning rate")
    parser.add_argument("--hidden-dim", type=int, default=128, help="Hidden layer dimension")
    args = parser.parse_args()
    train(args)
