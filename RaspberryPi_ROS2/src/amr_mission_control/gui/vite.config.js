import { defineConfig } from "vite";
import react from "@vitejs/plugin-react";

// Matches a package in node_modules, on Windows and Linux paths.
const pkg = (names) => new RegExp(`[\\\\/]node_modules[\\\\/](?:${names})[\\\\/]`);

export default defineConfig({
  plugins: [react()],
  build: {
    rolldownOptions: {
      output: {
        codeSplitting: {
          groups: [
            { name: "react", test: pkg("react|react-dom|scheduler"), priority: 20 },
            { name: "three", test: pkg("three|three-stdlib|@react-three"), priority: 10 },
            { name: "ros", test: pkg("roslib"), priority: 10 },
            { name: "ui", test: pkg("radix-ui|@radix-ui|motion|framer-motion|lucide-react"), priority: 10 },
          ],
        },
      },
    },
  },
});
