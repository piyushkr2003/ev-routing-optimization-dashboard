# EV Routing Optimization Dashboard

A decision-support system for optimizing electric vehicle (EV) delivery routes under real-world constraints such as vehicle capacity, battery range, and operational cost.

---

## 🚀 Overview

This project solves a real-world logistics problem by optimizing EV delivery routes while considering:

* Vehicle capacity constraints
* Battery range limitations
* Cost efficiency
* Real-world road distances (via OSRM)

The system not only generates optimized routes but also provides actionable recommendations to improve fleet efficiency.

---

## ⚙️ Features

* Route optimization using Google OR-Tools
* Battery feasibility analysis
* Cost calculation and savings estimation
* Real-world distance computation using OSRM API
* Interactive Streamlit dashboard
* Detailed vehicle-level route breakdown
* Map visualization with route plotting

---

## 🧠 Tech Stack

* Python
* OR-Tools
* Streamlit
* Pandas
* Folium
* OSRM API

---

## ▶️ How to Run

1. Clone the repository:

```bash
git clone https://github.com/piyushkr2003/ev-routing-optimization-dashboard.git
cd ev-routing-optimization-dashboard
```

2. Install dependencies:

```bash
pip install -r requirements.txt
```

3. Run the app:

```bash
python -m streamlit run app.py
```

---

## 📊 Example Use Case

* Logistics companies optimizing EV fleets
* Last-mile delivery planning
* Cost reduction analysis
* Smart city transportation systems

---

## 📈 Key Highlights

* Integrates optimization + real-world constraints
* Uses road-network distances instead of straight-line estimates
* Provides decision-level insights, not just route outputs

---

## 👤 Author

Piyush Kumar
